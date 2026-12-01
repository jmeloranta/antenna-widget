/*
 * Bandmaster V & 160m Preamp Controller (GTK4)
 * Integrated with ShackLAN Protocol Engine (protocol.h / protocol.c)
 */

#include "protocol.h"
#include <errno.h>
#include <fcntl.h>
#include <glib-unix.h>
#include <gtk/gtk.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

// Serial devices
#define DEVICE_BM5   "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_B003ISA1-if00-port0"
#define DEVICE_RELAY "/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_6e05ad07c81cf111b936c8e40f0f12f8-if00-port0"

// Global state
static int fd_relay = -1;
static int tx_on = 0;
static int band_data = 0;
static int preamp_state = 0;
static gboolean initial_bog_set = FALSE;
static gboolean simple_table_loaded = FALSE;
static gboolean labels_seeded = FALSE;
static guint bm5_io_watch_id = 0;

// GTK Widgets
static GtkWidget *lbl_band;
static GtkWidget *lbl_ant;
static GtkWidget *lbl_sm;
static GtkWidget *lbl_link;
static GtkWidget *btn_preamp;
static GtkWidget *btn_bog[4];

static void setup_relay_tty(int fd, speed_t baud) {
  struct termios param;

  if (tcgetattr(fd, &param) < 0) {
    perror("tcgetattr failed");
    exit(EXIT_FAILURE);
  }
  cfmakeraw(&param);
  param.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
  param.c_cflag |= (CS8 | CREAD | CLOCAL);
  param.c_cc[VMIN] = 0;
  param.c_cc[VTIME] = 0;
  cfsetispeed(&param, baud);
  cfsetospeed(&param, baud);
  if (tcsetattr(fd, TCSANOW, &param) < 0) {
    perror("tcsetattr failed");
    exit(EXIT_FAILURE);
  }
}

static void set_preamp_state(int state) {
  if (fd_relay < 0) {
    fd_relay = open(DEVICE_RELAY, O_RDWR | O_NOCTTY);
    if (fd_relay < 0) {
      perror("Can't open USB relay device");
      exit(EXIT_FAILURE);
    }
    setup_relay_tty(fd_relay, B9600);
  }
  preamp_state = state ? 1 : 0;
  gtk_button_set_label(GTK_BUTTON(btn_preamp), preamp_state ? "ON" : "OFF");
  const char *cmd = preamp_state ? "AT+CH1=1" : "AT+CH1=0";
  if (write(fd_relay, cmd, 8) < 0) {
    perror("Failed writing to USB relay");
  }
}

static void on_preamp_clicked(GtkWidget *w, gpointer d) {
  (void)w;
  (void)d;
  set_preamp_state(!preamp_state);
}

static void update_bog_buttons_sensitivity(void) {
  gboolean allowed = (band_data >= 60 && !tx_on);
  for (int i = 0; i < 4; i++) {
    gtk_widget_set_sensitive(btn_bog[i], allowed);
  }
}

static void select_bog(uint8_t slot, const char *name) {
  if (band_data < 60 || tx_on) return;

  // Fallback 12-band table: Bands 1-4 (160m..60m) use selected BOG slot
  uint8_t table[SL_MAX_BANDS + 1] = {
    0x00,
    slot, slot, slot, slot,
    0x04, 0x02, 0x03, 0x02, 0x03, 0x02, 0x03, 0x01
  };

  // Preserve live EEPROM assignments for bands 5..12 (40m..6m) if loaded
  if (simple_table_loaded) {
    for (int b = 5; b <= SL_MAX_BANDS; b++) {
      if (sl_state.simple_table[b] != 0) {
        table[b] = sl_state.simple_table[b];
      }
    }
  }

  printf("%s selected (Slot %02X)\n", name, slot);
  sl_write_simple_table(table);
}

static void on_bog_ne(GtkWidget *w, gpointer d) { (void)w; (void)d; select_bog(0x06, "BOG NE"); }
static void on_bog_sw(GtkWidget *w, gpointer d) { (void)w; (void)d; select_bog(0x07, "BOG SW"); }
static void on_bog_nw(GtkWidget *w, gpointer d) { (void)w; (void)d; select_bog(0x08, "BOG NW"); }
static void on_bog_se(GtkWidget *w, gpointer d) { (void)w; (void)d; select_bog(0x09, "BOG SE"); }

// Decode ShackLAN v13 Band Code (1..12) to meters
static int decode_band_code(int code) {
  switch (code) {
  case 1:  return 160;
  case 2:  return 80;
  case 3:  return 75;
  case 4:  return 60;
  case 5:  return 40;
  case 6:  return 30;
  case 7:  return 20;
  case 8:  return 17;
  case 9:  return 15;
  case 10: return 12;
  case 11: return 10;
  case 12: return 6;
  default: return 0;
  }
}

// Decode ShackLAN v13 $45 StackMatch Bitmask using protocol.h constants
static void format_stack_match(uint8_t mask, char *out, size_t out_sz) {
  const char *base = "Unknown";

  if (mask & SL_SM_AUX) {
    base = "AUX";
  } else {
    switch (mask & SL_SM_ALL_3) {
    case 0x00:          base = "No antenna"; break;
    case SL_SM_TOP:     base = "Top antenna"; break;
    case SL_SM_MID:     base = "Mid antenna"; break;
    case SL_SM_TOPMID:  base = "Top+mid antennas"; break;
    case SL_SM_BOT:     base = "Bottom antenna"; break;
    case SL_SM_TOPBOT:  base = "Top+bot antennas"; break;
    case SL_SM_MIDBOT:  base = "Mid+bot antennas"; break;
    case SL_SM_ALL_3:   base = "All antennas"; break;
    }
  }

  if (mask & SL_SM_PHASE) {
    snprintf(out, out_sz, "%s + Phase", base);
  } else {
    snprintf(out, out_sz, "%s", base);
  }
}

static int mask_to_slot_index(uint16_t mask) {
  for (int i = 0; i < SL_MAX_ANTENNAS; i++) {
    if (mask & (1U << i)) return i;
  }
  return -1;
}

static gboolean bog_ne_already_configured(void) {
  for (int b = 1; b <= 4; b++) {
    if (sl_state.simple_table[b] != 0x06) {
      return FALSE;
    }
  }
  return TRUE;
}

static void refresh_ui_from_state(void) {
  char markup[256];
  static int last_band_data = -1;

  // 1. Update Band & Frequency from current radio state
  int r = sl_state.current_radio;
  if (r >= 1 && r <= SL_MAX_RADIOS) {
    const SlRadioState *rad = &sl_state.radios[r];
    band_data = decode_band_code(rad->radio_band);

    if (band_data > 0) {
      if (rad->freq_khz > 0) {
        snprintf(markup, sizeof(markup),
                 "<span color='blue'>%d m (%.3f MHz)</span>",
                 band_data, rad->freq_khz / 1000.0);
      } else {
        snprintf(markup, sizeof(markup), "<span color='blue'>%d m</span>", band_data);
      }
      gtk_label_set_markup(GTK_LABEL(lbl_band), markup);
    }

    // 2. Update Active Antenna & Relays
    int slot_idx = mask_to_slot_index(rad->ant_mask);
    if (slot_idx >= 0 && slot_idx < SL_MAX_ANTENNAS) {
      snprintf(markup, sizeof(markup),
               "<span color='blue'>%s%s (relays = %016b)</span>",
               sl_state.ant_labels[slot_idx],
               rad->auto_mode ? "" : " [MAN]",
               sl_state.relay_mask);
    } else {
      snprintf(markup, sizeof(markup),
               "<span color='blue'>No antenna%s (relays = %016b)</span>",
               rad->auto_mode ? "" : " [MAN]",
               sl_state.relay_mask);
    }
    gtk_label_set_markup(GTK_LABEL(lbl_ant), markup);
  }

  // 3. Update StackMatch Status (PB-3 or PB-2)
  uint8_t sm_mask = sl_state.pb3_status[sl_state.pb3_unit];
  if (sm_mask == 0) {
    sm_mask = sl_state.pb2_status[sl_state.pb2_unit];
  }
  if (sm_mask != 0) {
    tx_on = (sm_mask & 0x80) ? 1 : 0; // Bit 7 = TxAct
    char sm_text[64];
    format_stack_match(sm_mask, sm_text, sizeof(sm_text));
    snprintf(markup, sizeof(markup),
             "<span color='%s'>%s (%s)</span>",
             tx_on ? "red" : "blue",
             sm_text,
             tx_on ? "TX" : "RX");
    gtk_label_set_markup(GTK_LABEL(lbl_sm), markup);
  }

  update_bog_buttons_sensitivity();

  // Default BOG NE on startup once EEPROM table ($A2) is loaded and band >= 60m
  if (!initial_bog_set && simple_table_loaded && band_data >= 60 && sl_state.link_status == SL_LINK_OK) {
    initial_bog_set = TRUE;
    if (bog_ne_already_configured()) {
      printf("BOG NE (Slot 06) already active in BM-5 EEPROM.\n");
    } else {
      select_bog(0x06, "BOG NE (default)");
    }
  }

  // Automatic 160m preamplifier switching
  if (band_data > 0) {
    if (last_band_data != 160 && band_data == 160) {
      set_preamp_state(1);
    } else if (last_band_data == 160 && band_data != 160) {
      set_preamp_state(0);
    }
    last_band_data = band_data;
  }
}

/* =========================================================================
 * Protocol Callbacks
 * ========================================================================= */

static void on_sl_state_changed(void *user_data) {
  (void)user_data;
  refresh_ui_from_state();
}

static void on_sl_link_changed(SlLinkStatus status, void *user_data) {
  (void)user_data;
  switch (status) {
  case SL_LINK_DISCONNECTED:
    gtk_label_set_markup(GTK_LABEL(lbl_link), "<span color='red'>Disconnected</span>");
    break;
  case SL_LINK_CONNECTING:
    gtk_label_set_markup(GTK_LABEL(lbl_link), "Connecting...");
    break;
  case SL_LINK_OK:
    gtk_label_set_markup(GTK_LABEL(lbl_link), "<span color='green'>Online</span>");
    break;
  case SL_LINK_TIMEOUT:
    gtk_label_set_markup(GTK_LABEL(lbl_link), "<span color='red'>Offline (&gt;15s)</span>");
    break;
  }
}

static void on_sl_log(const char *msg, void *user_data) {
  (void)user_data;
  printf("[ShackLAN] %s\n", msg);
}

static void on_sl_packet(uint8_t src, uint8_t cmd, const uint8_t *payload, size_t len, void *user_data) {
  (void)payload;
  (void)len;
  (void)user_data;

  // Auto-adapt BM-5 unit offset if hardware is configured at a different offset
  if ((src & 0xF8) == SL_BASE_BM5) {
    uint8_t unit = src & 0x07;
    if (sl_state.bm5_unit != unit) {
      sl_state.bm5_unit = unit;
      sl_query_bm5_info();
    }
  }

  if (cmd == SL_MSG_SIMPLE_ANT_DATA || cmd == SL_MSG_SIMPLE_ANT_UPDATED) {
    simple_table_loaded = TRUE;
    refresh_ui_from_state();
  } else if (cmd == SL_MSG_STACK_MATCH) {
    refresh_ui_from_state();
  }
}

/* =========================================================================
 * GLib Event Loop Integration
 * ========================================================================= */

static gboolean on_protocol_tick(gpointer user_data) {

  (void)user_data;

  sl_tick(50); // Advance protocol timers by 50 ms
  return G_SOURCE_CONTINUE;
}

static gboolean on_bm5_data_ready(gint fd, GIOCondition condition, gpointer user_data) {

  (void)user_data;

  if (condition & (G_IO_ERR | G_IO_HUP | G_IO_NVAL)) {
    sl_disconnect();
    bm5_io_watch_id = 0;
    return G_SOURCE_REMOVE;
  }

  uint8_t rx_chunk[128];
  ssize_t n = read(fd, rx_chunk, sizeof(rx_chunk));
  if (n < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) return G_SOURCE_CONTINUE;
    perror("BM5 read error");
    sl_disconnect();
    bm5_io_watch_id = 0;
    return G_SOURCE_REMOVE;
  }
  if (n > 0) {
    sl_feed_rx(rx_chunk, (size_t)n);
  }
  return G_SOURCE_CONTINUE;
}

static void seed_fallback_labels(void) {

  if (labels_seeded) return;
  labels_seeded = TRUE;
  const char *defaults[SL_MAX_ANTENNAS] = {
    "6m beam", "WARC beam", "20-15-10 stack", "40m beam",
    "No antenna", "BOG NE", "BOG SW", "BOG NW",
    "BOG SE", "No antenna", "No antenna", "No antenna"
  };
  for (int i = 0; i < SL_MAX_ANTENNAS; i++) {
    snprintf(sl_state.ant_labels[i], sizeof(sl_state.ant_labels[i]), "%s", defaults[i]);
  }
}

static void on_activate(GtkApplication *app, gpointer user_data) {

  (void)user_data;
  GtkWindow *existing = gtk_application_get_active_window(app);

  if (existing != NULL) {
    gtk_window_present(existing);
    return;
  }
  GtkWidget *window = gtk_application_window_new(app);
  gtk_window_set_title(GTK_WINDOW(window), "Antenna Status");
  gtk_window_set_default_size(GTK_WINDOW(window), 350, 160);
  GtkWidget *vbox = gtk_box_new(GTK_ORIENTATION_VERTICAL, 6);
  gtk_widget_set_margin_top(vbox, 8);
  gtk_widget_set_margin_bottom(vbox, 8);
  gtk_widget_set_margin_start(vbox, 8);
  gtk_widget_set_margin_end(vbox, 8);
  const char *titles[] = {"ShackLAN:", "Band:", "Antenna:", "Stack match:"};
  GtkWidget **labels[] = {&lbl_link, &lbl_band, &lbl_ant, &lbl_sm};
  for (int i = 0; i < 4; i++) {
    GtkWidget *hbox = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 4);
    GtkWidget *t = gtk_label_new(titles[i]);
    gtk_label_set_xalign(GTK_LABEL(t), 0.0);
    *labels[i] = gtk_label_new("-----");
    gtk_widget_set_hexpand(*labels[i], TRUE);
    gtk_box_append(GTK_BOX(hbox), t);
    gtk_box_append(GTK_BOX(hbox), *labels[i]);
    gtk_box_append(GTK_BOX(vbox), hbox);
  }
  GtkWidget *hbox_bog = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 4);
  const char *bog_names[] = {"BOG NE", "BOG SW", "BOG NW", "BOG SE"};
  GCallback bog_cbs[] = {
    G_CALLBACK(on_bog_ne), G_CALLBACK(on_bog_sw),
    G_CALLBACK(on_bog_nw), G_CALLBACK(on_bog_se)
  };
  for (int i = 0; i < 4; i++) {
    btn_bog[i] = gtk_button_new_with_label(bog_names[i]);
    gtk_widget_set_hexpand(btn_bog[i], TRUE);
    g_signal_connect(btn_bog[i], "clicked", bog_cbs[i], NULL);
    gtk_box_append(GTK_BOX(hbox_bog), btn_bog[i]);
  }
  update_bog_buttons_sensitivity();
  gtk_box_append(GTK_BOX(vbox), hbox_bog);
  GtkWidget *hbox_pre = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 4);
  GtkWidget *pre_title = gtk_label_new("160 m preamplifier:");
  gtk_label_set_xalign(GTK_LABEL(pre_title), 0.0);
  gtk_widget_set_hexpand(pre_title, TRUE);
  btn_preamp = gtk_button_new_with_label("OFF");
  g_signal_connect(btn_preamp, "clicked", G_CALLBACK(on_preamp_clicked), NULL);
  gtk_box_append(GTK_BOX(hbox_pre), pre_title);
  gtk_box_append(GTK_BOX(hbox_pre), btn_preamp);
  gtk_box_append(GTK_BOX(vbox), hbox_pre);
  gtk_window_set_child(GTK_WINDOW(window), vbox);
  set_preamp_state(0);
  // Initialize ShackLAN protocol engine
  SlCallbacks cbs = {
    .on_state_changed = on_sl_state_changed,
    .on_link_changed  = on_sl_link_changed,
    .on_log           = on_sl_log,
    .on_packet        = on_sl_packet
  };
  sl_init(&cbs, NULL);
  seed_fallback_labels();
  int fd = sl_connect(DEVICE_BM5, false); // 57600 bps
  if (fd < 0) {
    perror("Can't open BM5 device");
    exit(EXIT_FAILURE);
  }
  bm5_io_watch_id = g_unix_fd_add(fd, G_IO_IN | G_IO_ERR | G_IO_HUP, on_bm5_data_ready, NULL);
  g_timeout_add(50, on_protocol_tick, NULL); // 50ms tick drives heartbeat, retries & staggered queries
  gtk_window_present(GTK_WINDOW(window));
}

int main(int argc, char *argv[]) {

  GtkApplication *app = gtk_application_new("net.aa6kj.ant", G_APPLICATION_DEFAULT_FLAGS);

  g_signal_connect(app, "activate", G_CALLBACK(on_activate), NULL);
  int status = g_application_run(G_APPLICATION(app), argc, argv);
  if (bm5_io_watch_id > 0) {
    g_source_remove(bm5_io_watch_id);
  }
  sl_disconnect();
  if (fd_relay >= 0) close(fd_relay);
  g_object_unref(app);
  return status;
}

