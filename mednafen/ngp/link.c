/* The SNK link cable, carried over the frontend's link bus (libretro link
 * interface v1, RETRO_ENVIRONMENT_GET_LINK_INTERFACE).
 *
 * The Neo Geo Pocket's serial port is a UART: each end clocks its own bytes out
 * and a byte that arrives lands in SC0BUF and raises INTRX0. There is no master
 * and no shared clock, so the cable is two byte streams, one each way.
 *
 * The port's clock is the CPU's 6.144 MHz tick, own_clock. While the port is
 * attached every retro_run covers exactly NGP_FRAME_TICKS of it, ending by
 * emulated time; the last instruction's overshoot is carried into the next run.
 *
 * A byte sent is stamped at or after this port's promise, a grain ahead of
 * where the port last published itself, and broadcast. The bus hands a message
 * over only once its landing tick is below the grant, and this core never
 * starts an instruction at or past a grant, so every byte is in the inbox
 * before own_clock reaches its landing tick. The comms hooks hand it to the
 * guest from that tick on. */

#include <string.h>

#include <libretro.h>

#include "link.h"
#include "system.h"
#include "../state.h"
#include "../state_helpers.h"

extern retro_log_printf_t log_cb;

/* The TLCS-900H's 6.144 MHz, the unit TLCS900h_interpret() counts in (515 a
 * scanline, 199 lines, 59.95 frames). */
#define LINK_CLOCK_RATE ((uint64_t)6144000)

/* How far ahead of its local tick the port promises, and so how far it asks to
 * run at each advance: four scanlines. A byte at the 19200 baud every SNK title
 * uses takes about 3200 ticks, so a byte is late by less than its own length;
 * the BIOS polls the receiver once a scanline anyway. */
#define LINK_GRAIN ((uint64_t)2060)

/* One byte on the wire at 19200 baud, start and stop bits included. */
#define LINK_BYTE_TICKS ((uint64_t)3200)

/* ngp-sio payload: 8 bytes, byte 0 the kind, byte 2 the value. */
#define LINK_MSG_SIZE 8
#define LINK_MSG_BYTE 1
#define LINK_MSG_RTS  2

#define INBOX_MAX 256

static const struct retro_link_port_info link_port_info =
{
   0, RETRO_LINK_PROTOCOL_NGP_SIO, "Link cable", LINK_CLOCK_RATE, 2, 0, 0
};
static const struct retro_link_port_info *const link_ports[] = { &link_port_info, NULL };

static struct retro_link_interface link_if;
static bool link_ok;
static retro_link_port_t *link_port;

/* Ticks this machine has run, cable or not: the emulated clock, and the port's
 * clock while it is attached. */
static uint64_t own_clock;
/* The tick the current retro_run started at (its frame edge), and where its
 * span ends. own_clock may stand past edge by the last run's overshoot. */
static uint64_t edge;
static uint64_t frame_end;
/* The promise last published, and the latest grant. */
static uint64_t promise;
static uint64_t grant;
static uint32_t peers;

static uint64_t line_free;
/* When the byte a game last wrote to SC0BUF finishes shifting out; 0 = none.
 * Kept even with no cable in: the UART completes into thin air regardless. */
static uint64_t tx_done_at;

static uint8_t inbox[INBOX_MAX];
static uint64_t inbox_tick[INBOX_MAX];
static uint32_t inbox_count;
/* How many at the front have raised INTRX0. They stay in the inbox, which is
 * also the BIOS's receive buffer, until a BIOS read takes them. */
static uint32_t inbox_raised;

/* The cable's handshake pair: each end's RTS output is the other's CTS input,
 * and several games wait on it between messages rather than on a byte. 0 is
 * asserted, as COMONRTS writes it; a pin nobody drives reads 1. */
#define RTS_MAX 64
static uint8_t local_rts = 1;
static uint8_t peer_rts = 1;
static uint8_t rts_unsaid;
static uint8_t rts_val[RTS_MAX];
static uint64_t rts_tick[RTS_MAX];
static uint32_t rts_count;

static bool due(uint64_t tick)
{
   return tick <= own_clock;
}

static void say(enum retro_log_level level, const char *msg, unsigned a, int b)
{
   if (log_cb)
      log_cb(level, msg, a, b);
}

void ngp_link_init(retro_environment_t env)
{
   memset(&link_if, 0, sizeof(link_if));
   link_if.interface_version = RETRO_LINK_INTERFACE_VERSION;
   link_if.ports             = link_ports;
   link_if.flags             = 0;
   link_ok = env(RETRO_ENVIRONMENT_GET_LINK_INTERFACE, &link_if)
      && link_if.interface_version >= 1;
}

void ngp_link_start(void)
{
   if (!link_ok || link_port)
      return;
   link_port = link_if.attach(0, RETRO_LINK_PROTOCOL_NGP_SIO, LINK_CLOCK_RATE);
   peers = 0;
   inbox_count = 0;
   inbox_raised = 0;
   rts_count = 0;
   edge = own_clock;
   frame_end = edge;
   promise = own_clock;
   grant = own_clock;
   if (!link_port)
      say(RETRO_LOG_WARN, "Link cable: the frontend refused port %u%d\n", 0, 0);
}

void ngp_link_stop(void)
{
   if (!link_port)
      return;
   link_if.detach(link_port);
   link_port = NULL;
   peers = 0;
}

void ngp_link_reset(void)
{
   /* The reset button. The clock carries on, and what is on the wire for
    * this machine still reaches it: nothing of the link changes. */
}

bool ngp_link_attached(void)
{
   return link_port != NULL;
}

static void drop_front(void);
void ngp_link_set_rts(uint8_t value);

static void pump(void)
{
   uint8_t buf[LINK_MSG_SIZE];
   uint64_t tick;
   unsigned from;
   size_t len;

   for (;;)
   {
      len = sizeof(buf);
      if (!link_if.recv_msg(link_port, &tick, &from, buf, &len))
      {
         if (len == 0)
            break;
         /* Longer than any ngp-sio message: not ours. */
         link_if.recv_msg(link_port, NULL, NULL, NULL, NULL);
         continue;
      }
      if (len != LINK_MSG_SIZE)
         continue;
      if (buf[0] == LINK_MSG_RTS)
      {
         if (rts_count < RTS_MAX)
         {
            rts_val[rts_count] = buf[2] & 1;
            rts_tick[rts_count] = tick;
            rts_count++;
         }
      }
      else if (buf[0] == LINK_MSG_BYTE)
      {
         /* A game with its own receive handler never reads through the BIOS,
          * so what it has already been handed is let go to make room. */
         if (inbox_count == INBOX_MAX && inbox_raised > 0)
            drop_front();
         if (inbox_count < INBOX_MAX)
         {
            inbox[inbox_count] = buf[2];
            inbox_tick[inbox_count] = tick;
            inbox_count++;
         }
         else
            say(RETRO_LOG_WARN, "Link cable: inbox full, byte dropped%u%d\n", 0, 0);
      }
   }
}

static void refresh_peers(void)
{
   unsigned count = 0;
   int id = link_if.peers(link_port, &count);
   uint32_t was = peers;

   peers = (id < 0) ? 0 : count;
   if (peers != was)
   {
      /* The far end has to be told where this one's RTS stands; a pin with
       * nothing on it reads released. */
      rts_count = 0;
      peer_rts = 1;
      rts_unsaid = 1;
      say(RETRO_LOG_INFO, "Link cable: %u machine(s) on the wire, this one is %d\n",
          peers, id);
   }
}

/* Publish `local`, promise a grain beyond it, and ask for `request`, never past
 * the promise or this run's end. Then take every message now receivable. */
static void advance(uint64_t local, uint64_t request)
{
   if (promise < local + LINK_GRAIN)
      promise = local + LINK_GRAIN;
   if (request > promise)
      request = promise;
   if (request > frame_end)
      request = frame_end;
   grant = link_if.advance(link_port, local, promise, request, NULL);
   pump();
}

/* Where the port stands: the clock, or the grant if the last instruction
 * ran past it, which counts as having stopped there. */
static uint64_t stand(void)
{
   return (grant != RETRO_LINK_UNBOUNDED && own_clock > grant) ? grant : own_clock;
}

/* Before the next instruction: make sure it starts below the grant. */
static void hold_to_grant(void)
{
   while (own_clock < frame_end && grant != RETRO_LINK_UNBOUNDED && own_clock >= grant)
      advance(stand(), stand() + LINK_GRAIN);
}

void ngp_link_frame_begin(void)
{
   if (!link_port)
      return;
   /* Only a state from another session can leave the clock outside this
    * run's span; start the span where the machine stands. */
   if (own_clock < edge || own_clock - edge >= NGP_FRAME_TICKS)
      edge = own_clock;
   frame_end = edge + NGP_FRAME_TICKS;
   advance(edge, edge);
   refresh_peers();
   if (rts_unsaid && peers >= 2)
      ngp_link_set_rts(local_rts);
   hold_to_grant();
}

bool ngp_link_frame_running(void)
{
   return own_clock < frame_end;
}

void ngp_link_frame_end(void)
{
   if (!link_port)
      return;
   /* An instruction that ran past the grant may have finished the span; the
    * port stands at the grant until the peers let it reach the end. */
   while (grant != RETRO_LINK_UNBOUNDED && grant < frame_end)
      advance(grant, frame_end);
   advance(frame_end, frame_end);
   edge = frame_end;
}

void ngp_link_ran(unsigned ticks)
{
   own_clock += ticks;
   if (link_port)
      hold_to_grant();
}

static void drop_front(void)
{
   inbox_count--;
   memmove(&inbox[0], &inbox[1], inbox_count);
   memmove(&inbox_tick[0], &inbox_tick[1], inbox_count * sizeof(inbox_tick[0]));
   if (inbox_raised > 0)
      inbox_raised--;
}

bool ngp_link_arrived(uint8_t *data)
{
   if (!link_port || inbox_raised >= inbox_count || !due(inbox_tick[inbox_raised]))
      return false;
   *data = inbox[inbox_raised++];
   return true;
}

unsigned ngp_link_waiting(void)
{
   unsigned n = 0;
   if (!link_port)
      return 0;
   while (n < inbox_count && due(inbox_tick[n]))
      n++;
   return n;
}

bool system_comms_poll(uint8_t *buffer)
{
   if (!link_port || inbox_count == 0 || !due(inbox_tick[0]))
      return false;
   if (buffer)
      *buffer = inbox[0];
   return true;
}

bool system_comms_read(uint8_t *buffer)
{
   if (!system_comms_poll(buffer))
      return false;
   if (buffer)
      drop_front();
   return true;
}

static void send_msg(uint8_t type, uint8_t value, uint64_t tick)
{
   uint8_t msg[LINK_MSG_SIZE];

   if (tick < promise)
      tick = promise;
   memset(msg, 0, sizeof(msg));
   msg[0] = type;
   msg[2] = value;
   link_if.send_msg(link_port, tick, RETRO_LINK_BROADCAST, msg, sizeof(msg));
}

void ngp_link_set_rts(uint8_t value)
{
   value &= 1;
   if (!link_port)
   {
      local_rts = value;
      return;
   }
   if (value == local_rts && !rts_unsaid)
      return;
   local_rts = value;
   if (peers < 2)
   {
      rts_unsaid = 1;
      return;
   }
   rts_unsaid = 0;
   send_msg(LINK_MSG_RTS, value, own_clock + LINK_GRAIN);
}

uint8_t ngp_link_cts(void)
{
   if (!link_port || peers < 2)
      return 1;
   while (rts_count > 0 && due(rts_tick[0]))
   {
      peer_rts = rts_val[0];
      rts_count--;
      memmove(&rts_val[0], &rts_val[1], rts_count);
      memmove(&rts_tick[0], &rts_tick[1], rts_count * sizeof(rts_tick[0]));
   }
   return peer_rts;
}

void ngp_link_tx_direct(uint8_t data)
{
   uint64_t start = own_clock;
   if (tx_done_at > start)
      start = tx_done_at;
   tx_done_at = start + LINK_BYTE_TICKS;
   system_comms_write(data);
}

bool ngp_link_tx_done(void)
{
   if (tx_done_at == 0 || own_clock < tx_done_at)
      return false;
   tx_done_at = 0;
   return true;
}

void system_comms_write(uint8_t data)
{
   if (!link_port || peers < 2)
      return;

   if (line_free < own_clock + LINK_GRAIN)
      line_free = own_clock + LINK_GRAIN;
   send_msg(LINK_MSG_BYTE, data, line_free);
   line_free += LINK_BYTE_TICKS;
}

uint64_t ngp_link_own_clock(void)
{
   return own_clock;
}

/* The link's half of a savestate, every tick as it stands: a load puts the
 * port back where the state was taken, and the frontend restores the bus to
 * the same instant. Nothing here is reset or re-synced on a load. */
int ngp_link_StateAction(void *data, int load, int data_only)
{
   SFORMAT StateRegs[] =
   {
      SFVARN(own_clock, "own_clock"),
      SFVARN(tx_done_at, "tx_done_at"),
      SFVARN(edge, "edge"),
      SFVARN(frame_end, "frame_end"),
      SFVARN(promise, "promise"),
      SFVARN(grant, "grant"),
      SFVARN(peers, "peers"),
      SFVARN(line_free, "line_free"),
      SFARRAYN(inbox, INBOX_MAX, "inbox"),
      SFARRAY64N(inbox_tick, INBOX_MAX, "inbox_tick"),
      SFVARN(inbox_count, "inbox_count"),
      SFVARN(inbox_raised, "inbox_raised"),
      SFVARN(local_rts, "local_rts"),
      SFVARN(peer_rts, "peer_rts"),
      SFVARN(rts_unsaid, "rts_unsaid"),
      SFARRAYN(rts_val, RTS_MAX, "rts_val"),
      SFARRAY64N(rts_tick, RTS_MAX, "rts_tick"),
      SFVARN(rts_count, "rts_count"),
      SFEND
   };

   if (!MDFNSS_StateAction(data, load, data_only, StateRegs, "LINK", true))
      return 0;

   if (load)
   {
      if (inbox_count > INBOX_MAX)
         inbox_count = INBOX_MAX;
      if (inbox_raised > inbox_count)
         inbox_raised = inbox_count;
      if (rts_count > RTS_MAX)
         rts_count = RTS_MAX;
   }
   return 1;
}
