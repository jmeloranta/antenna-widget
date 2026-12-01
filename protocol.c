/*
 * ShackLAN fumctions.
 *
 */

#define _GNU_SOURCE
#include "protocol.h"
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <dirent.h>
#include <limits.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <errno.h>

#define SL_MAX_TRIES       3
#define SL_RETRY_DELAY_MS  700
#define SL_RETRY_SLOTS     16
#define SL_PING_INTERVAL   2250
#define SL_LINK_TIMEOUT    15000
#define SL_MACRO_INTERVAL  1500

#define SL_IDX_0 0
#define SL_IDX_1 1
#define SL_IDX_2 2
#define SL_IDX_3 3
#define SL_IDX_4 4
#define SL_IDX_5 5
#define SL_IDX_6 6
#define SL_IDX_7 7
#define SL_IDX_8 8
#define SL_IDX_9 9

typedef struct {
    bool     active;
    uint8_t  dest;
    uint8_t  cmd;
    uint8_t  expected_resp;
    uint8_t  attempts;
    uint8_t  data[SL_DATA_LEN];
    size_t   len;
    uint32_t elapsed_ms;
} SlRetryEntry;

const char *SL_BAND_NAMES[SL_MAX_BANDS + 1] = {
    "None", "160m", "80m", "75m", "60m", "40m", "30m",
    "20m", "17m", "15m", "12m", "10m", "6m"
};

SlBusState sl_state;

static SlCallbacks  sl_cbs;
static void        *sl_cb_data = NULL;
static SlRetryEntry retry_slots[SL_RETRY_SLOTS];
static char         rx_line[SL_PORT_LEN];
static size_t       rx_len = 0;

/* Staggered query state machines */
static uint8_t      bm5_info_step        = 0;
static uint32_t     bm5_info_ms          = 0;
static uint8_t      bm5_relay_read_next  = 0;
static uint32_t     bm5_relay_read_ms    = 0;

static void sl_log(const char *fmt, ...) {

  if (!sl_cbs.on_log) return;
  char buf[SL_LOG_LEN];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  sl_cbs.on_log(buf, sl_cb_data);
}

static void set_link_status(SlLinkStatus st) {

  if (sl_state.link_status != st) {
    sl_state.link_status = st;
    if (sl_cbs.on_link_changed) {
      sl_cbs.on_link_changed(st, sl_cb_data);
    }
  }
}

static void clear_all_retries(void) {

  memset(retry_slots, 0, sizeof(retry_slots));
  bm5_info_step = 0;
  bm5_relay_read_next = 0;
}

static void ack_retry_slot(uint8_t src, uint8_t msg_cmd) {

  for (int i = 0; i < SL_RETRY_SLOTS; i++) {
    if (retry_slots[i].active &&
	retry_slots[i].expected_resp == msg_cmd &&
	(retry_slots[i].dest == src || retry_slots[i].dest == SL_ADDR_BROADCAST)) {
      retry_slots[i].active = false;
      break;
    }
  }
}

static void send_raw_frame(const char *frame) {

  if (sl_state.fd < 0) return;
  size_t len = strlen(frame);
  ssize_t wr = write(sl_state.fd, frame, len);
  (void)wr;
}

static void send_cmd(uint8_t dest, uint8_t cmd, const uint8_t *data, size_t len) {

  char pkt[SL_PKT_LEN];
  int pos = snprintf(pkt, sizeof(pkt), "[R%02XT%02XH", dest, cmd);
  for (size_t i = 0; i < len && pos < (int)sizeof(pkt) - 4; i++) {
    pos += snprintf(pkt + pos, sizeof(pkt) - pos, "%02X", data[i]);
  }
  pkt[pos++] = ']';
  pkt[pos++] = '\r';
  pkt[pos] = '\0';
  send_raw_frame(pkt);
}

static void send_cmd_ack(uint8_t dest, uint8_t cmd, const uint8_t *data, size_t len, uint8_t expected_resp) {

  send_cmd(dest, cmd, data, len);
  if (sl_state.fd < 0 || expected_resp == 0 || dest == SL_ADDR_BROADCAST) return;
  
  int slot = -1;
  for (int i = 0; i < SL_RETRY_SLOTS; i++) {
    if (retry_slots[i].active && retry_slots[i].dest == dest && retry_slots[i].cmd == cmd) {
      slot = i;
      break;
    }
    if (slot < 0 && !retry_slots[i].active) {
      slot = i;
    }
  }
  if (slot < 0) return;
  
  SlRetryEntry *re = &retry_slots[slot];
  re->active = true;
  re->dest = dest;
  re->cmd = cmd;
  re->expected_resp = expected_resp;
  re->attempts = 1;
  re->elapsed_ms = 0;
  re->len = len < sizeof(re->data) ? len : sizeof(re->data);
  if (re->len > 0 && data) {
    memcpy(re->data, data, re->len);
  }
}

void sl_init(const SlCallbacks *cbs, void *user_data) {

  memset(&sl_state, 0, sizeof(sl_state));
  sl_state.fd = -1;
  sl_state.current_radio = 1;
  sl_state.bm5_unit = 1;
  sl_state.pb2_unit = 1;
  sl_state.pb3_unit = 1;
  sl_state.sq4_unit = 1;
  sl_state.sal_unit = 1;
  sl_state.dv_unit  = 1;
  sl_state.rc16_unit = 1;
  
  for (int i = 0; i < SL_MAX_ANTENNAS; i++) {
    snprintf(sl_state.ant_labels[i], sizeof(sl_state.ant_labels[i]), "Ant %d", i + 1);
  }
  for (int r = 1; r <= SL_MAX_RADIOS; r++) {
    sl_state.radios[r].auto_mode = true;
    sl_state.radios[r].band = 5;
    sl_state.radios[r].ant_mask = 0x08;
    sl_state.radios[r].last_mask[SL_IDX_5] = 0x08;
  }
  
  if (cbs) sl_cbs = *cbs;
  sl_cb_data = user_data;
  clear_all_retries();
}

void sl_set_baud(bool legacy_9600) {

  sl_state.legacy_baud = legacy_9600;
  if (sl_state.fd < 0) return;
  struct termios tio;
  if (tcgetattr(sl_state.fd, &tio) == 0) {
    speed_t spd = legacy_9600 ? B9600 : B57600;
    cfsetispeed(&tio, spd);
    cfsetospeed(&tio, spd);
    tcsetattr(sl_state.fd, TCSANOW, &tio);
  }
}

int sl_connect(const char *port_selection, bool legacy_9600) {

  sl_disconnect();
  sl_state.legacy_baud = legacy_9600;
  
  char dev_path[PATH_MAX + 32];
  if (port_selection[SL_IDX_0] == '/') {
    snprintf(dev_path, sizeof(dev_path), "%s", port_selection);
  } else {
    char id_name[PATH_MAX];
    snprintf(id_name, sizeof(id_name), "%s", port_selection);
    char *paren = strstr(id_name, " (/dev/");
    if (paren) *paren = '\0';
    snprintf(dev_path, sizeof(dev_path), "/dev/serial/by-id/%s", id_name);
  }
  
  int fd = open(dev_path, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) return -1;
  
  struct termios tio;
  memset(&tio, 0, sizeof(tio));
  tcgetattr(fd, &tio);
  cfmakeraw(&tio);
  speed_t spd = legacy_9600 ? B9600 : B57600;
  cfsetispeed(&tio, spd);
  cfsetospeed(&tio, spd);
  tio.c_cflag |= (CLOCAL | CREAD | CS8);
  tio.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
  tcsetattr(fd, TCSANOW, &tio);
  
  sl_state.fd = fd;
  sl_state.ping_accum_ms = 0;
  sl_state.macro_accum_ms = 0;
  rx_len = 0;
  set_link_status(SL_LINK_CONNECTING);
  send_raw_frame("[LINK]\r");
  return fd;
}

void sl_disconnect(void) {

  clear_all_retries();
  if (sl_state.fd >= 0) {
    close(sl_state.fd);
    sl_state.fd = -1;
  }
  sl_state.link_timeout_ms = 0;
  rx_len = 0;
  set_link_status(SL_LINK_DISCONNECTED);
}

size_t sl_enumerate_ports(char entries[][SL_PORT_LEN], size_t max_entries, const char *saved_port, size_t *selected_idx) {

  size_t count = 0;
  bool found = false;
  char seen_targets[SL_SEEN_MAX][PATH_MAX];
  size_t seen_count = 0;
  if (selected_idx) *selected_idx = 0;
  
  DIR *by_id = opendir("/dev/serial/by-id");
  if (by_id) {
    struct dirent *ent;
    while ((ent = readdir(by_id)) != NULL && count < max_entries) {
      if (ent->d_name[SL_IDX_0] == '.') continue;
      char link_path[PATH_MAX + 32];
      char resolved[PATH_MAX];
      snprintf(link_path, sizeof(link_path), "/dev/serial/by-id/%s", ent->d_name);
      if (realpath(link_path, resolved) != NULL) {
	if (seen_count < SL_SEEN_MAX) {
	  snprintf(seen_targets[seen_count++], PATH_MAX, "%s", resolved);
	}
	snprintf(entries[count], SL_PORT_LEN, "%.255s (%.240s)", ent->d_name, resolved);
	size_t id_len = strlen(ent->d_name);
	if (!found && saved_port && saved_port[SL_IDX_0] != '\0' &&
	    (strcmp(entries[count], saved_port) == 0 ||
	     strcmp(link_path, saved_port) == 0 ||
	     strcmp(resolved, saved_port) == 0 ||
	     (strncmp(saved_port, ent->d_name, id_len) == 0 &&
	      (saved_port[id_len] == '\0' || saved_port[id_len] == ' ')))) {
	  if (selected_idx) *selected_idx = count;
	  found = true;
	}
	count++;
      }
    }
    closedir(by_id);
  }
  
  DIR *d = opendir("/dev");
  if (d) {
    struct dirent *ent;
    while ((ent = readdir(d)) != NULL && count < max_entries) {
      if (strncmp(ent->d_name, "ttyUSB", 6) == 0 ||
	  strncmp(ent->d_name, "ttyACM", 6) == 0 ||
	  strncmp(ent->d_name, "ttyAMA", 6) == 0 ||
	  strncmp(ent->d_name, "ttyS", 4) == 0) {
	char path[PATH_MAX + 16];
	snprintf(path, sizeof(path), "/dev/%s", ent->d_name);
	bool already = false;
	for (size_t k = 0; k < seen_count; k++) {
	  if (strcmp(seen_targets[k], path) == 0) {
	    already = true;
	    break;
	  }
	}
	if (!already) {
	  snprintf(entries[count], SL_PORT_LEN, "%.511s", path);
	  if (!found && saved_port && saved_port[SL_IDX_0] != '\0' &&
	      strcmp(path, saved_port) == 0) {
	    if (selected_idx) *selected_idx = count;
	    found = true;
	  }
	  count++;
	}
      }
    }
    closedir(d);
  }
  
  if (count == 0 && max_entries > 0) {
    snprintf(entries[SL_IDX_0], SL_PORT_LEN, "/dev/ttyUSB0");
    count = 1;
  }
  return count;
}

void sl_query_bm5_info(void) {

  if (sl_state.fd < 0) return;
  uint8_t addr = (uint8_t)(SL_BASE_BM5 + sl_state.bm5_unit);
  send_cmd_ack(addr, SL_CMD_GET_VERSION, NULL, 0, SL_MSG_VERSION);
  bm5_info_step = 1;
  bm5_info_ms = 0;
}

static uint8_t mask_to_slot(uint16_t mask) {

  for (uint8_t i = 0; i < SL_MAX_ANTENNAS; i++) {
    if (mask & (1U << i)) return i + 1;
  }
  return 0;
}

void sl_send_radio_state(void) {

  if (sl_state.fd < 0) return;
  
  if (sl_state.macro_mode) {
    uint8_t p12[SL_TEN] = {
      (sl_state.radios[SL_IDX_1].band >= 1 && sl_state.radios[SL_IDX_1].band <= SL_MAX_BANDS) ? (uint8_t)sl_state.radios[SL_IDX_1].band : 0x00,
      (uint8_t)(sl_state.radios[SL_IDX_1].ant_mask & 0xFF),
      (sl_state.radios[SL_IDX_2].band >= 1 && sl_state.radios[SL_IDX_2].band <= SL_MAX_BANDS) ? (uint8_t)sl_state.radios[SL_IDX_2].band : 0x00,
      (uint8_t)(sl_state.radios[SL_IDX_2].ant_mask & 0xFF),
      (uint8_t)(sl_state.radios[SL_IDX_1].rx_mask & 0xFF),
      (uint8_t)(sl_state.radios[SL_IDX_2].rx_mask & 0xFF),
      0x00, 0x00, 0x00, 0x00
    };
    send_cmd(SL_ADDR_BROADCAST, SL_CMD_DUAL_RADIO_12, p12, sizeof(p12));
    uint8_t p34[SL_TEN] = {
      (sl_state.radios[SL_IDX_3].band >= 1 && sl_state.radios[SL_IDX_3].band <= SL_MAX_BANDS) ? (uint8_t)sl_state.radios[SL_IDX_3].band : 0x00,
      (uint8_t)(sl_state.radios[SL_IDX_3].ant_mask & 0xFF),
      (sl_state.radios[SL_IDX_4].band >= 1 && sl_state.radios[SL_IDX_4].band <= SL_MAX_BANDS) ? (uint8_t)sl_state.radios[SL_IDX_4].band : 0x00,
      (uint8_t)(sl_state.radios[SL_IDX_4].ant_mask & 0xFF),
      (uint8_t)(sl_state.radios[SL_IDX_3].rx_mask & 0xFF),
      (uint8_t)(sl_state.radios[SL_IDX_4].rx_mask & 0xFF),
      0x00, 0x00, 0x00, 0x00
    };
    send_cmd(SL_ADDR_BROADCAST, SL_CMD_DUAL_RADIO_34, p34, sizeof(p34));
  } else {
    int r = sl_state.current_radio;
    uint8_t slot = mask_to_slot(sl_state.radios[r].ant_mask);
    if (slot > 0) {
      uint8_t payload[SL_TWO] = { (uint8_t)r, slot };
      send_cmd(SL_BASE_BM5 + sl_state.bm5_unit, SL_CMD_RADIO_ANTENNA, payload, SL_TWO);
    }
  }
}

void sl_send_macro_name(uint8_t radio) {

  if (sl_state.fd < 0 || radio < 1 || radio > SL_MAX_RADIOS) return;
  
  uint16_t mask = sl_state.radios[radio].ant_mask;
  const char *label = "No Antenna";
  int count = 0;
  int single_idx = -1;
  
  for (int i = 0; i < SL_MAX_ANTENNAS; i++) {
    if (mask & (1U << i)) {
      count++;
      single_idx = i;
    }
  }
  
  if (count == 1 && single_idx >= 0) {
    label = sl_state.ant_labels[single_idx];
  } else if (count > 1) {
    label = "Multiple";
  }
  
  uint8_t payload[SL_ELEVEN];
  payload[SL_IDX_0] = radio;
  memset(&payload[SL_IDX_1], ' ', SL_TEN);
  size_t len = strlen(label);
  if (len > SL_TEN) len = SL_TEN;
  memcpy(&payload[SL_IDX_1], label, len);
  
  send_cmd(SL_BASE_BM5 + sl_state.bm5_unit, SL_CMD_SHOW_MACRO_NAME, payload, SL_ELEVEN);
}

void sl_set_radio_band(uint8_t radio, uint8_t band) {

  uint8_t payload[SL_TWO] = { radio, band };
  send_cmd(SL_BASE_BM5 + sl_state.bm5_unit, SL_CMD_RADIO_BAND, payload, SL_TWO);
}

void sl_set_auto_mode(uint8_t radio) {

  send_cmd(SL_BASE_BM5 + sl_state.bm5_unit, SL_CMD_SET_AUTO_MODE, &radio, 1);
}

void sl_set_stack_match2(uint8_t cmd_byte) {

  send_cmd_ack(SL_BASE_STACK_MATCH2 + sl_state.pb2_unit, SL_CMD_SET_STACK_MATCH, &cmd_byte, 1, SL_MSG_STACK_MATCH);
}

void sl_set_stack_match3(uint8_t cmd_byte) {

  send_cmd_ack(SL_BASE_STACK_MATCH + sl_state.pb3_unit, SL_CMD_SET_STACK_MATCH, &cmd_byte, 1, SL_MSG_STACK_MATCH);
}

void sl_set_four_square(uint8_t dir) {

  send_cmd_ack(SL_BASE_FOUR_SQUARE + sl_state.sq4_unit, SL_CMD_SET_FOUR_SQUARE, &dir, 1, SL_MSG_FOUR_SQUARE);
}

void sl_set_dual_verticals(uint8_t dir) {

  send_cmd_ack(SL_BASE_DUAL_VERT + sl_state.dv_unit, SL_CMD_SET_DUAL_VERTICALS, &dir, 1, SL_MSG_DUAL_VERTICALS);
}

void sl_set_shared_apex(uint8_t val) {

  uint8_t addr = sl_state.sal_learned_addr ? sl_state.sal_learned_addr : (uint8_t)(SL_BASE_SHARED_APEX + sl_state.sal_unit);
  send_cmd_ack(addr, SL_CMD_SET_SHARED_APEX, &val, 1, SL_MSG_SHARED_APEX);
}

void sl_read_simple_table(void) {

  send_cmd_ack(SL_BASE_BM5 + sl_state.bm5_unit, SL_CMD_GET_SIMPLE_ANT, NULL, 0, SL_MSG_SIMPLE_ANT_DATA);
}

void sl_write_simple_table(const uint8_t table[SL_MAX_BANDS + 1]) {

  uint8_t payload[SL_MAX_BANDS];
  for (int b = 1; b <= SL_MAX_BANDS; b++) {
    sl_state.simple_table[b] = table[b];
    payload[b - 1] = table[b];
  }
  send_cmd_ack(SL_BASE_BM5 + sl_state.bm5_unit, SL_CMD_SET_SIMPLE_ANT, payload, SL_MAX_BANDS, SL_MSG_SIMPLE_ANT_UPDATED);
}

void sl_read_complex_table(uint8_t radio, uint8_t band) {

  uint8_t req[SL_TWO] = { radio, band };
  send_cmd_ack(SL_BASE_BM5 + sl_state.bm5_unit, SL_CMD_GET_ANT_CONFIG8, req, SL_TWO, SL_MSG_COMPLEX_ANT_DATA);
}

void sl_write_complex_table(uint8_t radio, uint8_t band, const uint8_t opts[SL_MAX_OPTIONS]) {

  uint8_t payload[SL_TWO + SL_MAX_OPTIONS];
  payload[SL_IDX_0] = radio;
  payload[SL_IDX_1] = band;
  for (int i = 0; i < SL_MAX_OPTIONS; i++) {
    sl_state.complex_table[radio][band][i] = opts[i];
    payload[SL_TWO + i] = opts[i];
  }
  send_cmd_ack(SL_BASE_BM5 + sl_state.bm5_unit, SL_CMD_SET_ANT_CONFIG8, payload, sizeof(payload), SL_MSG_COMPLEX_ANT_UPD);
}

void sl_write_antenna_names(void) {

  uint8_t addr = (uint8_t)(SL_BASE_BM5 + sl_state.bm5_unit);
  for (int s = 0; s < SL_MAX_ANTENNAS; s++) {
    uint8_t payload[SL_ELEVEN];
    payload[SL_IDX_0] = (uint8_t)(s + 1);
    memset(&payload[SL_IDX_1], ' ', SL_TEN);
    size_t len = strlen(sl_state.ant_labels[s]);
    if (len > SL_TEN) len = SL_TEN;
    memcpy(&payload[SL_IDX_1], sl_state.ant_labels[s], len);
    send_cmd_ack(addr, SL_CMD_SET_ANTENNA_NAME, payload, SL_ELEVEN, SL_MSG_ANTENNA_NAME_UPD);
  }
}

void sl_read_bm5_relays(void) {

  bm5_relay_read_next = 1;
  bm5_relay_read_ms = 70;
}

void sl_write_bm5_relays(void) {

  uint8_t addr = (uint8_t)(SL_BASE_BM5 + sl_state.bm5_unit);
  for (int s = 1; s <= SL_MAX_ANTENNAS; s++) {
    uint16_t mask = sl_state.bm5_slot_relays[s];
    uint8_t payload[SL_THREE] = { (uint8_t)s, (uint8_t)(mask >> 8), (uint8_t)(mask & 0xFF) };
    send_cmd_ack(addr, SL_CMD_SET_RELAY_CONFIG, payload, SL_THREE, SL_MSG_RELAY_CONFIG_UPD);
  }
}

void sl_read_rc16_relays(uint8_t radio, uint8_t band) {

  uint8_t u = (sl_state.rc16_unit >= 1 && sl_state.rc16_unit <= 5) ? sl_state.rc16_unit : 1;
  uint8_t req[SL_TWO] = { radio, band };
  send_cmd_ack(SL_BASE_RELAY_DRIVER + u, SL_CMD_GET_RELAY_CONFIG, req, SL_TWO, SL_MSG_RELAY_CONFIG);
}

void sl_write_rc16_relays(uint8_t radio, uint8_t band) {

  uint8_t u = (sl_state.rc16_unit >= 1 && sl_state.rc16_unit <= 5) ? sl_state.rc16_unit : 1;
  uint8_t payload[SL_TWO + SL_MAX_OPTIONS * SL_TWO];
  payload[SL_IDX_0] = radio;
  payload[SL_IDX_1] = band;
  for (int opt = 0; opt < SL_MAX_OPTIONS; opt++) {
    uint16_t mask = sl_state.relay_matrix[radio][band][opt];
    payload[SL_TWO + opt * SL_TWO]     = (uint8_t)(mask >> 8);
    payload[SL_TWO + opt * SL_TWO + 1] = (uint8_t)(mask & 0xFF);
  }
  send_cmd_ack(SL_BASE_RELAY_DRIVER + u, SL_CMD_SET_RELAY_CONFIG, payload, sizeof(payload), SL_MSG_RELAY_CONFIG_UPD);
}

void sl_test_relays(bool is_bm5, uint16_t mask) {

  uint8_t u = (sl_state.rc16_unit >= 1 && sl_state.rc16_unit <= 5) ? sl_state.rc16_unit : 1;
  uint8_t addr = is_bm5 ? (uint8_t)(SL_BASE_BM5 + sl_state.bm5_unit) : (uint8_t)(SL_BASE_RELAY_DRIVER + u);
  uint8_t payload[SL_TWO] = { (uint8_t)(mask >> 8), (uint8_t)(mask & 0xFF) };
  send_cmd(addr, SL_CMD_TEST_RELAYS, payload, SL_TWO);
}

void sl_read_segments(void) {

  uint8_t zero = 0x00;
  send_cmd_ack(SL_BASE_BM5 + sl_state.bm5_unit, SL_CMD_GET_FREQ_SEGMENTS, &zero, 1, SL_MSG_SEGMENT_DATA);
}

void sl_write_segment(uint8_t seg, uint16_t lower_khz, uint16_t upper_khz) {

  if (seg < 1 || seg > SL_MAX_SEGMENTS) return;
  sl_state.seg_lower[seg] = lower_khz;
  sl_state.seg_upper[seg] = upper_khz;
  uint8_t payload[SL_IDX_5] = {
    seg,
    (uint8_t)(lower_khz >> 8), (uint8_t)(lower_khz & 0xFF),
    (uint8_t)(upper_khz >> 8), (uint8_t)(upper_khz & 0xFF)
  };
  send_cmd_ack(SL_BASE_BM5 + sl_state.bm5_unit, SL_CMD_SET_FREQ_SEGMENT, payload, sizeof(payload), SL_MSG_SEGMENT_DATA_UPD);
}

static void parse_packet(const char *line) {
  
  if (strcmp(line, "[LINKOK]") == 0) {
    bool was_disconnected = (sl_state.link_status != SL_LINK_OK);
    sl_state.link_timeout_ms = SL_LINK_TIMEOUT;
    set_link_status(SL_LINK_OK);
    if (was_disconnected) {
      sl_query_bm5_info();
    }
    return;
  }
  size_t slen = strlen(line);
  if (slen < 14 || line[SL_IDX_0] != '[' || line[SL_IDX_1] != 'T' ||
      line[SL_IDX_4] != 'R' || line[SL_IDX_9] != 'H' || line[SL_MAX_BANDS] != 'M') {
    return;
  }
  unsigned int cmd = 0, dest = 0, src = 0, chan = 0;
  if (sscanf(line + 2, "%02X", &cmd) != 1) return;
  if (sscanf(line + 5, "%02X", &dest) != 1) return;
  if (sscanf(line + 7, "%02X", &src) != 1) return;
  if (sscanf(line + 10, "%02X", &chan) != 1) return;
  (void)dest;
  (void)chan;
  uint8_t payload[SL_DATA_LEN];
  size_t plen = 0;
  for (size_t i = 13; i + 1 < slen && line[i] != ']' && plen < sizeof(payload); i += 2) {
    unsigned int b = 0;
    if (sscanf(line + i, "%02X", &b) != 1) break;
    payload[plen++] = (uint8_t)b;
  }
  ack_retry_slot((uint8_t)src, (uint8_t)cmd);
  uint8_t base = (uint8_t)(src & 0xF8);
  uint8_t unit = (uint8_t)(src & 0x07);
  bool changed = false;
  switch (cmd) {
  case SL_CMD_RADIO_BAND_ANT: /* $13 */
    if (plen >= 4) {
      uint8_t r = payload[SL_IDX_0];
      uint8_t b = payload[SL_IDX_1];
      uint16_t freq = (plen >= 6) ? (uint16_t)((payload[SL_IDX_4] << 8) | payload[SL_IDX_5]) : 0;
      if (r >= 1 && r <= SL_MAX_RADIOS && b >= 1 && b <= SL_MAX_BANDS) {
	sl_state.radios[r].radio_band = b;
	sl_state.radios[r].freq_khz = freq;
	if (sl_state.radios[r].auto_mode) {
	  sl_state.radios[r].band = b;
	  if (sl_state.radios[r].last_mask[b] != 0) {
	    sl_state.radios[r].ant_mask = sl_state.radios[r].last_mask[b];
	  }
	}
	changed = true;
      }
    }
    break;
  case SL_MSG_BM5_STATUS: /* $C4 */
    if (plen >= 10 && base == SL_BASE_BM5 && (unit == 0 || unit == sl_state.bm5_unit)) {
      uint8_t slot     = payload[SL_IDX_0];
      bool    bm5_auto = (payload[SL_IDX_1] != 0);
      int     rad      = sl_state.current_radio;
      sl_state.relay_mask = ((uint16_t)payload[SL_IDX_8] << 8) | payload[SL_IDX_9];
      if (rad >= 1 && rad <= SL_MAX_RADIOS) {
	sl_state.radios[rad].auto_mode = bm5_auto;
	if (slot >= 1 && slot <= SL_MAX_ANTENNAS) {
	  sl_state.radios[rad].ant_mask = (uint16_t)(1U << (slot - 1));
	} else if (slot == 0) {
	  sl_state.radios[rad].ant_mask = 0;
	}
      }
      changed = true;
    }
    break;
  case SL_MSG_RELAY_STATUS: /* $C1 */
    if (plen >= 2) {
      sl_state.relay_mask = ((uint16_t)payload[SL_IDX_0] << 8) | payload[SL_IDX_1];
      changed = true;
    }
    break;
  case SL_MSG_STACK_MATCH: /* $45 */
    if (plen >= 1 && unit >= 1 && unit <= SL_MAX_UNITS) {
      if (base == SL_BASE_STACK_MATCH) {
	sl_state.pb3_status[unit] = payload[SL_IDX_0];
      } else if (base == SL_BASE_STACK_MATCH2) {
	sl_state.pb2_status[unit] = payload[SL_IDX_0];
      }
      changed = true;
    }
    break;
  case SL_MSG_FOUR_SQUARE: /* $41 */
    if (plen >= 1 && unit >= 1 && unit <= SL_MAX_UNITS) {
      sl_state.sq4_status[unit] = payload[SL_IDX_0];
      changed = true;
    }
    break;
  case SL_MSG_DUAL_VERTICALS: /* $49 */
    if (plen >= 1 && unit >= 1 && unit <= SL_MAX_UNITS) {
      sl_state.dv_status[unit] = payload[SL_IDX_0];
      changed = true;
    }
    break;
  case SL_MSG_SHARED_APEX: /* $4B */
    if (plen >= 2) {
      sl_state.sal_learned_addr = (uint8_t)src;
      uint8_t idx = (unit >= 1 && unit <= SL_MAX_UNITS) ? unit : 1;
      sl_state.sal_mode[idx] = payload[SL_IDX_0];
      sl_state.sal_heading[idx] = payload[SL_IDX_1];
      changed = true;
    }
    break;
  case SL_MSG_VERSION: /* $CB */
    if (plen > 0) {
      size_t clen = plen < sizeof(sl_state.fw_version) - 1 ? plen : sizeof(sl_state.fw_version) - 1;
      memcpy(sl_state.fw_version, payload, clen);
      sl_state.fw_version[clen] = '\0';
      sl_log("BM-5 Firmware: %s", sl_state.fw_version);
      changed = true;
    }
    break;
  case SL_MSG_DECODER_CONFIG: /* $A8 */
    if (plen >= 1) {
      sl_log("Hardware descriptor ($%02X): ProdID=0x%02X (%zu bytes)", src, payload[SL_IDX_0], plen);
    }
    break;
  case SL_MSG_ANTENNA_NAME:     /* $D1 */
  case SL_MSG_ANTENNA_NAME_UPD: /* $D2 */
    if (plen >= 11) {
      uint8_t slot = payload[SL_IDX_0];
      if (slot >= 1 && slot <= SL_MAX_ANTENNAS) {
	char nm[SL_ELEVEN];
	memcpy(nm, &payload[SL_IDX_1], SL_TEN);
	nm[SL_TEN] = '\0';
	for (int k = 9; k >= 0 && nm[k] == ' '; k--) nm[k] = '\0';
	if (nm[SL_IDX_0] != '\0') {
	  snprintf(sl_state.ant_labels[slot - 1], sizeof(sl_state.ant_labels[slot - 1]), "%s", nm);
	}
	changed = true;
      }
    }
    break;
  case SL_MSG_SIMPLE_ANT_DATA:    /* $A2 */
  case SL_MSG_SIMPLE_ANT_UPDATED: /* $A3 */
    if (plen >= 12) {
      size_t offset = (plen >= 13 && payload[SL_IDX_0] == 0x00) ? 1 : 0;
      for (int b = 1; b <= SL_MAX_BANDS; b++) {
	sl_state.simple_table[b] = payload[offset + (size_t)b - 1];
      }
      sl_log("Simple 12-band table %s.", cmd == SL_MSG_SIMPLE_ANT_UPDATED ? "updated" : "loaded");
    }
    break;
  case SL_MSG_COMPLEX_ANT_DATA: /* $A4 */
  case SL_MSG_COMPLEX_ANT_UPD:  /* $A5 */
    if (plen >= 10) {
      uint8_t r = payload[SL_IDX_0], b = payload[SL_IDX_1];
      if (r >= 1 && r <= SL_MAX_RADIOS && b >= 1 && b <= SL_MAX_BANDS) {
	for (int opt = 0; opt < SL_MAX_OPTIONS; opt++) {
	  sl_state.complex_table[r][b][opt] = payload[SL_TWO + opt];
	}
	sl_log("Complex table R%u Band %s %s.", r, SL_BAND_NAMES[b],
	       cmd == SL_MSG_COMPLEX_ANT_UPD ? "updated" : "loaded");
      }
    }
    break;
  case SL_MSG_RELAY_CONFIG:     /* $A6 */
  case SL_MSG_RELAY_CONFIG_UPD: /* $A7 */
    if (base == SL_BASE_BM5 && plen >= 3) {
      uint8_t slot = payload[SL_IDX_0];
      if (slot >= 1 && slot <= SL_MAX_ANTENNAS) {
	uint16_t mask = ((uint16_t)payload[SL_IDX_1] << 8) | payload[SL_IDX_2];
	sl_state.bm5_slot_relays[slot] = mask;
	sl_log("BM-5 Slot %u relay mask 0x%04X %s.", slot, mask,
	       cmd == SL_MSG_RELAY_CONFIG_UPD ? "updated" : "loaded");
      }
    } else if (plen >= 18) {
      uint8_t r = payload[SL_IDX_0], b = payload[SL_IDX_1];
      if (r >= 1 && r <= SL_MAX_RADIOS && b >= 1 && b <= SL_MAX_BANDS) {
	for (int opt = 0; opt < SL_MAX_OPTIONS; opt++) {
	  uint16_t mask = ((uint16_t)payload[SL_TWO + opt * SL_TWO] << 8) | payload[SL_TWO + opt * SL_TWO + 1];
	  sl_state.relay_matrix[r][b][opt] = mask;
	}
	sl_log("RC-16 Relay matrix R%u Band %s %s.", r, SL_BAND_NAMES[b],
	       cmd == SL_MSG_RELAY_CONFIG_UPD ? "updated" : "loaded");
      }
    }
    break;
  case SL_MSG_SEGMENT_DATA:     /* $B0 */
  case SL_MSG_SEGMENT_DATA_UPD: /* $B1 */
    if (plen >= 5) {
      uint8_t seg = payload[SL_IDX_0];
      if (seg >= 1 && seg <= SL_MAX_SEGMENTS) {
	sl_state.seg_lower[seg] = ((uint16_t)payload[SL_IDX_1] << 8) | payload[SL_IDX_2];
	sl_state.seg_upper[seg] = ((uint16_t)payload[SL_IDX_3] << 8) | payload[SL_IDX_4];
	sl_log("Segment %u: %u - %u kHz", seg, sl_state.seg_lower[seg], sl_state.seg_upper[seg]);
      }
    }
    break;
  case SL_MSG_INVALID_DATA: /* $EE */
    sl_log("Device $%02X reported Invalid Data ($EE).", src);
    break;
  default:
    sl_log("RX %s", line);
    break;
  }
  if (changed && sl_cbs.on_state_changed) {
    sl_cbs.on_state_changed(sl_cb_data);
  }
  if (sl_cbs.on_packet) {
    sl_cbs.on_packet((uint8_t)src, (uint8_t)cmd, payload, plen, sl_cb_data);
  }
}

void sl_feed_rx(const uint8_t *buf, size_t len) {

  for (size_t i = 0; i < len; i++) {
    char c = (char)buf[i];
    if (c == '\r' || c == '\n') {
      if (rx_len > 0) {
	rx_line[rx_len] = '\0';
	parse_packet(rx_line);
	rx_len = 0;
      }
    } else if (c >= 32 && c <= 126 && rx_len < sizeof(rx_line) - 1) {
      rx_line[rx_len++] = c;
    }
  }
}

void sl_tick(uint32_t elapsed_ms) {
  
  if (sl_state.fd < 0) return;
  /* Link timeout watchdog */
  if (sl_state.link_timeout_ms > 0) {
    if (elapsed_ms >= sl_state.link_timeout_ms) {
      sl_state.link_timeout_ms = 0;
      set_link_status(SL_LINK_TIMEOUT);
    } else {
      sl_state.link_timeout_ms -= elapsed_ms;
    }
  }
  /* Periodic [LINK] heartbeat */
  sl_state.ping_accum_ms += elapsed_ms;
  if (sl_state.ping_accum_ms >= SL_PING_INTERVAL) {
    sl_state.ping_accum_ms = 0;
    send_raw_frame("[LINK]\r");
  }
  /* Staggered BM-5 startup queries ($20 -> $4D -> $0A) */
  if (bm5_info_step > 0) {
    bm5_info_ms += elapsed_ms;
    uint8_t addr = (uint8_t)(SL_BASE_BM5 + sl_state.bm5_unit);
    if (bm5_info_step == 1 && bm5_info_ms >= 200) {
      uint8_t zero = 0x00;
      send_cmd_ack(addr, SL_CMD_GET_ANTENNA_NAME, &zero, 1, SL_MSG_ANTENNA_NAME);
      bm5_info_step = 2;
      bm5_info_ms = 0;
    } else if (bm5_info_step == 2 && bm5_info_ms >= 600) {
      send_cmd_ack(addr, SL_CMD_GET_SIMPLE_ANT, NULL, 0, SL_MSG_SIMPLE_ANT_DATA);
      bm5_info_step = 0;
      bm5_info_ms = 0;
    }
  }
  
  /* Periodic Macro mode state broadcast */
  if (sl_state.macro_mode) {
    sl_state.macro_accum_ms += elapsed_ms;
    if (sl_state.macro_accum_ms >= SL_MACRO_INTERVAL) {
      sl_state.macro_accum_ms = 0;
      sl_send_radio_state();
      sl_send_macro_name((uint8_t)sl_state.current_radio);
    }
  }
  
  /* Staggered BM-5 12-slot relay matrix read */
  if (bm5_relay_read_next >= 1 && bm5_relay_read_next <= SL_MAX_ANTENNAS) {
    bm5_relay_read_ms += elapsed_ms;
    if (bm5_relay_read_ms >= 70) {
      bm5_relay_read_ms = 0;
      uint8_t slot = bm5_relay_read_next++;
      send_cmd_ack(SL_BASE_BM5 + sl_state.bm5_unit, SL_CMD_GET_RELAY_CONFIG, &slot, 1, SL_MSG_RELAY_CONFIG);
      if (bm5_relay_read_next > SL_MAX_ANTENNAS) {
	bm5_relay_read_next = 0;
      }
    }
  }
  /* 700 ms / 3-attempt ACK retry queue */
  for (int i = 0; i < SL_RETRY_SLOTS; i++) {
    if (!retry_slots[i].active) continue;
    retry_slots[i].elapsed_ms += elapsed_ms;
    if (retry_slots[i].elapsed_ms >= SL_RETRY_DELAY_MS) {
      retry_slots[i].elapsed_ms = 0;
      if (retry_slots[i].attempts >= SL_MAX_TRIES) {
	sl_log("Timeout waiting for $%02X from $%02X (cmd $%02X)",
	       retry_slots[i].expected_resp, retry_slots[i].dest, retry_slots[i].cmd);
	retry_slots[i].active = false;
      } else {
	retry_slots[i].attempts++;
	send_cmd(retry_slots[i].dest, retry_slots[i].cmd, retry_slots[i].data, retry_slots[i].len);
      }
    }
  }
}
