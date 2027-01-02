/* A pin read whose answer does not come in time (seen on a Pi Zero's USB port under load) is asked once more, after the
 * late answer was read away. The fake device answers in order, as the real one, so a late answer that stays would be
 * taken for the next request's. Run: tests/run.sh */
#include "fake_libusb.h"
#define PINEDIO_XFER_MS 50   /* the wait for a callback that never comes, 3000 in the library */
#define PINEDIO_DRAIN_MS 500 /* deinit's whole time, the end of a real thread in it; 50 is too short on a busy PC */
#include "../libpinedio-usb.c"
#include "fake_helpers.h"

#define LOW_HIGH(pin) { { 0, 0 }, { (pin) < 8 ? 1 << (pin) : 0, (pin) < 8 ? 0 : 1 << ((pin) - 8) } }
#define LIMIT_MS 2000   /* a wait in this file that takes longer has failed */

typedef int32_t (*pin_read)(struct pinedio_inst *, uint32_t);
static struct pinedio_inst g_inst;

/* The next IN transfers end with these statuses, the ones after them complete. */
static void in_ends(int n, enum libusb_transfer_status a, enum libusb_transfer_status b) {
  g_fake_in_status[0] = a;
  g_fake_in_status[1] = b;
  __atomic_store_n(&g_fake_in_status_i, 0, __ATOMIC_SEQ_CST);
  __atomic_store_n(&g_fake_in_status_n, n, __ATOMIC_SEQ_CST);
}
/* A fresh device whose pin is LOW at the first question and HIGH at every later one. */
static void start(uint32_t pin) {
  const uint8_t says[2][2] = LOW_HIGH(pin);
  devices(1);
  g_fake_io_ok = g_fake_fifo = 1;
  g_fake_nanswers = g_fake_partial = 0;
  memcpy(g_fake_says, says, sizeof(says));
  memcpy(g_fake_in, says[1], 2);
  g_fake_nsays = 2;
  g_inst = fresh(NULL);
  assert(pinedio_init(&g_inst, NULL) == 0);
  g_fake_asked = g_fake_nlimits = 0;
}
static void end(void) {
  in_ends(0, 0, 0);
  g_fake_fail_in_after = 0;
  assert(pinedio_deinit(&g_inst) == 0);
}
static void limits_were(int n, const unsigned *want) {
  assert(g_fake_nlimits == n && !memcmp(g_fake_limits, want, sizeof(*want) * (size_t) n));
}
/* Failed for good: the pins, SPI and a pin write are refused, and nothing reaches the device. */
static void nothing_goes_out_any_more(uint32_t pin) {
  uint8_t out[6] = {0}, in[6];
  int before = g_fake_submits;
  in_ends(0, 0, 0);
  g_fake_fail_in_after = 0;
  g_inst.options[PINEDIO_OPTION_AUTO_CS] = 0;
  assert(pinedio_get_irq_state(&g_inst, pin) == -1);
  assert(pinedio_digital_read(&g_inst, 0) == -1);
  assert(pinedio_transceive(&g_inst, out, in, 6) == -1);
  assert(pinedio_digital_write(&g_inst, 0, true) == -1);
  assert(g_fake_submits == before);
}

static void a_late_answer_is_not_the_next_one(pin_read read_pin, uint32_t pin) {
  start(pin);
  in_ends(1, LIBUSB_TRANSFER_TIMED_OUT, 0);
  assert(read_pin(&g_inst, pin) > 0);                  /* not the LOW that came late */
  limits_were(3, (const unsigned[]){ 1000, 20, 1000 });
  memset(g_fake_in, 0, 2);
  assert(read_pin(&g_inst, pin) == 0 && g_fake_nanswers == 0 && g_fake_asked == 3);
  end();
}
static void a_lost_answer_is_asked_again(uint32_t pin) {
  start(pin);
  g_fake_lost = 1;
  assert(pinedio_get_irq_state(&g_inst, pin) == 1);
  limits_were(3, (const unsigned[]){ 1000, 20, 1000 });
  assert(g_fake_asked == 2 && g_fake_nanswers == 0);
  end();
}
/* The longest report, five lines, is written whole: a cut last line would run into the program's next one. */
static void two_timeouts_are_reported_whole(void) {
  char text[1024];
  start(6);
  g_fake_lost = 2;
  fflush(stderr);
  FILE *log = tmpfile();
  int saved = dup(2);
  dup2(fileno(log), 2);
  int32_t ret = pinedio_digital_read(&g_inst, 6);
  dup2(saved, 2);
  close(saved);
  rewind(log);
  text[fread(text, 1, sizeof(text) - 1, log)] = '\0';
  fclose(log);
  int lines = 0;
  for (char *c = text; *c; c++) lines += *c == '\n';
  assert(ret == -1 && lines == 5 && text[strlen(text) - 1] == '\n');
  assert(strstr(text, "LIBUSB_TRANSFER_TIMED_OUT, 0 of 6 bytes\n"));
  end();
}
static void two_timeouts_are_a_failure(uint32_t pin) {
  start(pin);
  g_fake_lost = 2;
  assert(pinedio_get_irq_state(&g_inst, pin) == -1 && g_fake_asked == 2);
  nothing_goes_out_any_more(pin);
  end();
  assert(pinedio_init(&g_inst, NULL) == 0);             /* the same one opened again: it works */
  assert(pinedio_get_irq_state(&g_inst, pin) == 1);
  end();
}
/* Both answers come only after the call gave up, and an SPI transfer's behind them: a new open must not get them. */
static void an_open_reads_old_answers_away(uint32_t pin) {
  start(pin);
  in_ends(3, LIBUSB_TRANSFER_TIMED_OUT, LIBUSB_TRANSFER_TIMED_OUT);
  g_fake_in_status[2] = LIBUSB_TRANSFER_TIMED_OUT;
  assert(pinedio_get_irq_state(&g_inst, pin) == -1);
  end();
  assert(g_fake_nanswers == 2);
  g_fake_answer_len[g_fake_nanswers++] = 20;
  assert(pinedio_init(&g_inst, NULL) == 0 && g_fake_nanswers == 0);
  assert(pinedio_get_irq_state(&g_inst, pin) == 1);
  memset(g_fake_in, 0, 2);
  assert(pinedio_get_irq_state(&g_inst, pin) == 0 && g_fake_nanswers == 0);
  end();
}
/* An open goes on only when a read found nothing: else it fails, and not even CS is written. */
static int open_with(int n, int len) {
  start(10);
  end();
  for (int i = 0; i < n; i++) g_fake_answer_len[i] = len;
  g_fake_nanswers = n;
  return pinedio_init(&g_inst, NULL);
}
static void an_open_fails_when_old_answers_may_be_left(void) {
  assert(open_with(1, 32) == 0 && g_fake_nanswers == 0);        /* a full packet */
  end();
  assert(open_with(16, 6) == 0 && g_fake_nanswers == 0);
  end();
  assert(open_with(17, 6) == -3 && g_fake_nanswers == 0);       /* the next one works */
  assert(pinedio_init(&g_inst, NULL) == 0);
  assert(pinedio_get_irq_state(&g_inst, 10) == 0 && pinedio_get_irq_state(&g_inst, 10) == 1);   /* as start() set it */
  end();
  int before = g_fake_out_logn;
  in_ends(1, LIBUSB_TRANSFER_TIMED_OUT, 0);                     /* a part of an answer */
  g_fake_partial = 3;
  assert(pinedio_init(&g_inst, NULL) == -3);
  g_fake_partial = 0;
  in_ends(1, LIBUSB_TRANSFER_NO_DEVICE, 0);                     /* pulled */
  assert(pinedio_init(&g_inst, NULL) == -3);
  in_ends(0, 0, 0);
  assert(open_with(1, 40) == -3);                               /* does not fit a packet: overflow */
  g_fake_nanswers = 0;
  g_fake_hold_away = 1;                                         /* a callback that never comes */
  assert(pinedio_init(&g_inst, NULL) == -4 && g_inst.req_abandoned);   /* not freed: the caller must keep it */
  g_fake_hold_away = 0;
  assert(pinedio_deinit(&g_inst) == 0);
  assert(g_fake_out_logn == before + 1);                        /* the one of start(): no failed open wrote CS */
}
/* The first answer waits, but the read for it cannot be sent: it would be the second one's. */
static void a_failed_read_away_is_a_failure(uint32_t pin) {
  start(pin);
  in_ends(1, LIBUSB_TRANSFER_TIMED_OUT, 0);
  g_fake_in_submits = 0;
  g_fake_fail_in_after = 1;
  assert(pinedio_get_irq_state(&g_inst, pin) == -1 && g_fake_asked == 1);
  nothing_goes_out_any_more(pin);
  end();
}
static int g_cancels;
static void let_go_when_cancelled(void) { if (g_fake_cancels > g_cancels) g_fake_hold_in = 0; }
static void only_a_whole_request_is_asked_again(uint32_t pin) {
  start(pin);                                           /* the question and the answer time out together */
  g_fake_out_timeout = 1;
  assert(pinedio_get_irq_state(&g_inst, pin) == -1 && g_fake_asked == 0 && g_fake_nlimits == 1);
  nothing_goes_out_any_more(pin);
  end();
  start(pin);                                           /* a part of the answer came */
  g_fake_lost = 1;
  g_fake_partial = 3;
  assert(pinedio_get_irq_state(&g_inst, pin) == -1 && g_fake_asked == 1 && g_fake_nlimits == 1);
  nothing_goes_out_any_more(pin);
  end();
  start(pin);                                           /* the timeout came only after the call had given up */
  g_fake_lost = 1;
  g_cancels = g_fake_cancels;
  g_fake_hold_in = 1;
  g_fake_on_events = let_go_when_cancelled;
  assert(pinedio_get_irq_state(&g_inst, pin) == -1 && g_fake_asked == 1 && !g_inst.req_abandoned);
  g_fake_on_events = NULL;
  nothing_goes_out_any_more(pin);
  end();
}
static void a_gone_stick_is_a_failure(uint32_t pin) {
  start(pin);
  in_ends(1, LIBUSB_TRANSFER_NO_DEVICE, 0);
  assert(pinedio_get_irq_state(&g_inst, pin) == -1 && g_fake_asked == 1 && g_fake_nlimits == 1);
  end();
  start(pin);                                           /* pulled between the two questions */
  g_fake_lost = 1;
  in_ends(3, LIBUSB_TRANSFER_TIMED_OUT, LIBUSB_TRANSFER_TIMED_OUT);
  g_fake_in_status[2] = LIBUSB_TRANSFER_NO_DEVICE;
  assert(pinedio_get_irq_state(&g_inst, pin) == -1 && g_fake_asked == 2 && g_fake_nlimits == 3);
  end();
}
/* The callback of the read for a late answer never comes: the call ends all the same, the request is abandoned. */
static void a_stuck_read_away_ends(uint32_t pin) {
  start(pin);
  in_ends(1, LIBUSB_TRANSFER_TIMED_OUT, 0);
  g_fake_hold_away = 1;
  assert(pinedio_get_irq_state(&g_inst, pin) == -1);
  assert(g_inst.req_abandoned && g_fake_asked == 1);
  g_fake_hold_away = 0;
  end();
}
static void an_spi_transfer_is_not_repeated(void) {
  uint8_t out[1] = {0}, in[1];
  start(10);
  g_inst.options[PINEDIO_OPTION_AUTO_CS] = 0;
  in_ends(1, LIBUSB_TRANSFER_TIMED_OUT, 0);
  assert(pinedio_transceive(&g_inst, out, in, 1) == -1 && g_fake_nlimits == 1);
  end();
}

static void cb(void) {}
/* The library's own poll: does it fail when the first n answers are lost? */
static bool poll_fails(uint32_t pin, int n) {
  start(pin);
  g_fake_lost = n;
  assert(pinedio_attach_interrupt(&g_inst, pin, PINEDIO_INT_MODE_RISING, cb) == 0);
  bool failed = false;
  long long until = fake_now_ms() + LIMIT_MS;
  int asked = 0;
  while (!failed && asked < n + 3) {
    assert(fake_now_ms() < until);
    usleep(1000);
    failed = __atomic_load_n(&g_inst.in_error, __ATOMIC_SEQ_CST);
    asked = __atomic_load_n(&g_fake_asked, __ATOMIC_SEQ_CST);
  }
  assert(pinedio_deattach_interrupt(&g_inst, pin) == 0);
  end();
  return failed;
}

int main(void) {
  a_late_answer_is_not_the_next_one(pinedio_get_irq_state, 10);   /* the RX pins of the sticks: PineDio */
  a_late_answer_is_not_the_next_one(pinedio_get_irq_state, 11);
  a_late_answer_is_not_the_next_one(pinedio_digital_read, 6);     /* Meshstick */
  a_lost_answer_is_asked_again(10);
  two_timeouts_are_a_failure(10);
  two_timeouts_are_reported_whole();
  an_open_reads_old_answers_away(10);
  an_open_fails_when_old_answers_may_be_left();
  a_failed_read_away_is_a_failure(10);
  only_a_whole_request_is_asked_again(10);
  a_gone_stick_is_a_failure(10);
  a_stuck_read_away_ends(10);
  an_spi_transfer_is_not_repeated();
  assert(!poll_fails(10, 1));
  assert(poll_fails(10, 2));
  printf("test_late_answer: 15 passed\n");
  return 0;
}
