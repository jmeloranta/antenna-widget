/*
 * Bandmaster V & 160m Preamp Controller (GTK4)
 * Updated for ShackLAN Serial Protocol v13
 */

#include <errno.h>
#include <fcntl.h>
#include <glib-unix.h>
#include <gtk/gtk.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#define MAX_ANTENNAS 12
#define BM5_ADDR     0x29  // Base $28 + Unit offset 1 (auto-updated from incoming $C4)

// Serial devices
#define DEVICE_BM5   "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_B003ISA1-if00-port0"
#define DEVICE_RELAY "/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_6e05ad07c81cf111b936c8e40f0f12f8-if00-port0"

// Fallback names until BM5 responds to $4D (cmdGetAntennaName)
static char antenna_names[MAX_ANTENNAS][16] = {
    "6m beam", "WARC beam", "20-15-10 stack", "40m beam",
    "No antenna", "BOG NE", "BOG SW", "BOG NW",
    "BOG SE", "No antenna", "No antenna", "No antenna"
};

struct packet {
    unsigned int cmd;
    unsigned int dst;
    unsigned int src;
    unsigned int channel;
    char data[256];
};

// Global state
static int fd_bm5 = -1;
static int fd_relay = -1;
static unsigned int bm5_unit_addr = BM5_ADDR;
static int tx_on = 0;
static int band_data = 0;
static int preamp_state = 0;
static gboolean initial_bog_set = FALSE;
static gint64 last_rx_time_us = 0;

// GTK Widgets
static GtkWidget *lbl_band;
static GtkWidget *lbl_ant;
static GtkWidget *lbl_sm;
static GtkWidget *lbl_link;
static GtkWidget *btn_preamp;
static GtkWidget *btn_bog[4];

static void setup_tty(int fd, speed_t baud) {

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

static void send_bm5_raw(const char *cmd) {

  if (fd_bm5 < 0) return;
  if (write(fd_bm5, cmd, strlen(cmd)) < 0) {
    perror("Failed writing to BM5");
  }
}

static void set_preamp_state(int state) {

  if (fd_relay < 0) {
    fd_relay = open(DEVICE_RELAY, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_relay < 0) {
      perror("Can't open USB relay device");
      exit(EXIT_FAILURE);
    }
    setup_tty(fd_relay, B9600);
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

static void select_bog(int slot, const char *name) {

  if (band_data < 60 || tx_on) return;
  
  char cmd[64];
  snprintf(cmd, sizeof(cmd), "[R%02XT09H%02X%02X%02X%02X0402030203020301]\r",
	   bm5_unit_addr, slot, slot, slot, slot);
  
  printf("%s selected (Slot %02X)\n", name, slot);
  send_bm5_raw(cmd);
}

static void on_bog_ne(GtkWidget *w, gpointer d) { (void)w; (void)d; select_bog(0x06, "BOG NE"); }
static void on_bog_sw(GtkWidget *w, gpointer d) { (void)w; (void)d; select_bog(0x07, "BOG SW"); }
static void on_bog_nw(GtkWidget *w, gpointer d) { (void)w; (void)d; select_bog(0x08, "BOG NW"); }
static void on_bog_se(GtkWidget *w, gpointer d) { (void)w; (void)d; select_bog(0x09, "BOG SE"); }

// Decode ShackLAN v13 Band Code ($01..$0C) to meters
static int decode_band_code(unsigned int code) {
  switch (code) {
  case 0x01: return 160;
  case 0x02: return 80;
  case 0x03: return 75;
  case 0x04: return 60;
  case 0x05: return 40;
  case 0x06: return 30;
  case 0x07: return 20;
  case 0x08: return 17;
  case 0x09: return 15;
  case 0x0A: return 12;
  case 0x0B: return 10;
  case 0x0C: return 6;
  default:   return 0;
  }
}

// Decode ShackLAN v13 $45 StackMatch Bitmask
static void format_stack_match(unsigned int mask, char *out, size_t out_sz) {

  if (mask & 0x10) {
    snprintf(out, out_sz, "Phase");
    return;
  }
  if (mask & 0x08) {
    snprintf(out, out_sz, "AUX");
    return;
  }
  unsigned int ant_bits = mask & 0x07;
  switch (ant_bits) {
  case 0x00: snprintf(out, out_sz, "No antenna"); break;
  case 0x01: snprintf(out, out_sz, "Top antenna"); break;
  case 0x02: snprintf(out, out_sz, "Mid antenna"); break;
  case 0x03: snprintf(out, out_sz, "Top+mid antennas"); break;
  case 0x04: snprintf(out, out_sz, "Bottom antenna"); break;
  case 0x05: snprintf(out, out_sz, "Top+bot antennas"); break;
  case 0x06: snprintf(out, out_sz, "Mid+bot antennas"); break;
  case 0x07: snprintf(out, out_sz, "All antennas"); break;
  default:   snprintf(out, out_sz, "Unknown (0x%02X)", mask); break;
  }
}

static int parse_packet(const char *str, struct packet *pkt) {

  memset(pkt, 0, sizeof(*pkt));
  if (sscanf(str, "[T%2xR%2x%2xH%2xM%255[^]]",
	     &pkt->cmd, &pkt->dst, &pkt->src, &pkt->channel, pkt->data) != 5) {
    return -1;
  }
  return 0;
}

static void process_packet(const struct packet *pkt) {

  char markup[256];
  static int last_band_data = -1;
  
  switch (pkt->cmd) {
  case 0xC4: { // msgBM5Status: [Slot 1..12][Auto 1/0][6B Info][RelayHi][RelayLo]
    bm5_unit_addr = pkt->src; // Track exact BM5 unit address automatically
    unsigned int slot = 0, auto_mode = 0, relay = 0;
    if (sscanf(pkt->data, "%2x%2x%*12c%4x", &slot, &auto_mode, &relay) == 3 &&
	slot >= 1 && slot <= MAX_ANTENNAS) {
      snprintf(markup, sizeof(markup),
	       "<span color='blue'>%s%s (relays = %012b)</span>",
	       antenna_names[slot - 1],
	       auto_mode ? "" : " [MAN]",
	       relay);
    } else {
      snprintf(markup, sizeof(markup), "<span color='red'>Unknown</span>");
    }
    gtk_label_set_markup(GTK_LABEL(lbl_ant), markup);
    break;
  }
    
  case 0xD1: { // msgAntName: [Slot 1..12 (2 hex chars)][10B ASCII name (20 hex chars)]
    unsigned int slot = 0;
    if (sscanf(pkt->data, "%2x", &slot) == 1 && slot >= 1 && slot <= MAX_ANTENNAS) {
      char name[11] = {0};
      const char *hex_str = pkt->data + 2;
      size_t hex_len = strlen(hex_str);
      
      for (int i = 0; i < 10 && (size_t)(i * 2 + 1) < hex_len; i++) {
	unsigned int ch = 0;
	if (sscanf(hex_str + (i * 2), "%2x", &ch) == 1 && ch >= 0x20 && ch <= 0x7E) {
	  name[i] = (char)ch;
	} else {
	  name[i] = ' ';
	}
      }
      g_strchomp(name); // Trim trailing spaces
      if (name[0] != '\0') {
	snprintf(antenna_names[slot - 1], sizeof(antenna_names[0]), "%s", name);
      }
    }
    break;
  }
    
  case 0x45: { // msgStackMatchStatus: Bitmask
    unsigned int mask = 0;
    if (sscanf(pkt->data, "%2x", &mask) == 1) {
      tx_on = (mask & 0x80) ? 1 : 0; // Bit 7 = TxAct
      char sm_text[64];
      format_stack_match(mask, sm_text, sizeof(sm_text));
      snprintf(markup, sizeof(markup),
	       "<span color='%s'>%s (%s)</span>",
	       tx_on ? "red" : "blue",
	       sm_text,
	       tx_on ? "TX" : "RX");
      update_bog_buttons_sensitivity();
    } else {
      snprintf(markup, sizeof(markup), "<span color='red'>Parse error</span>");
    }
    gtk_label_set_markup(GTK_LABEL(lbl_sm), markup);
    break;
  }
    
  case 0x13: { // msgRadioBandAntStatus: [Radio][Band][TxMap][RxMap][FreqHi][FreqLo]
    unsigned int radio = 0, band_code = 0, tx_map = 0, rx_map = 0, freq_khz = 0;
    if (sscanf(pkt->data, "%2x%2x%2x%2x%4x",
	       &radio, &band_code, &tx_map, &rx_map, &freq_khz) >= 2) {
      band_data = decode_band_code(band_code);
      if (freq_khz > 0) {
	snprintf(markup, sizeof(markup),
		 "<span color='blue'>%d m (%.3f MHz)</span>",
		 band_data, freq_khz / 1000.0);
      } else {
	snprintf(markup, sizeof(markup), "<span color='blue'>%d m</span>", band_data);
      }
      gtk_label_set_markup(GTK_LABEL(lbl_band), markup);
      update_bog_buttons_sensitivity();
      
      if (!initial_bog_set && band_data >= 60) {
	initial_bog_set = TRUE;
	select_bog(0x06, "BOG NE (default)");
      }
      
      if (last_band_data != 160 && band_data == 160) {
	set_preamp_state(1);
      } else if (last_band_data == 160 && band_data != 160) {
	set_preamp_state(0);
      }
      last_band_data = band_data;
    }
    break;
  }
    
  case 0xA3:
    printf("Antenna settings updated.\n");
    break;
    
  default:
    break;
  }
}

// ShackLAN v13 Heartbeat: Send [LINK]\r every 2.25s and check 15s presence watchdog
static gboolean on_heartbeat_tick(gpointer user_data) {

  (void)user_data;

  send_bm5_raw("[LINK]\r");
  gint64 elapsed_ms = (g_get_monotonic_time() - last_rx_time_us) / 1000;
  if (last_rx_time_us > 0 && elapsed_ms > 15000) {
    gtk_label_set_markup(GTK_LABEL(lbl_link), "Offline (>15s)");
  }
  return G_SOURCE_CONTINUE;
}

static gboolean on_bm5_data_ready(gint fd, GIOCondition condition, gpointer user_data) {

  (void)user_data;
  static char line_buf[512];
  static size_t pos = 0;

  if (condition & (G_IO_ERR | G_IO_HUP | G_IO_NVAL)) {
    gtk_label_set_markup(GTK_LABEL(lbl_link), "Disconnected");
    return G_SOURCE_REMOVE;
  }
  char rx_chunk[128];
  ssize_t n = read(fd, rx_chunk, sizeof(rx_chunk));
  if (n < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) return G_SOURCE_CONTINUE;
    perror("BM5 read error");
    return G_SOURCE_REMOVE;
  }
  for (ssize_t i = 0; i < n; i++) {
    char c = rx_chunk[i];
    if (pos == 0 && (c == '\r' || c == '\n')) continue;
    if (c == '\r') {
      line_buf[pos] = '\0';
      last_rx_time_us = g_get_monotonic_time();
      gtk_label_set_markup(GTK_LABEL(lbl_link), "Online");
      if (strcmp(line_buf, "[LINKOK]") != 0) {
	struct packet pkt;
	if (parse_packet(line_buf, &pkt) == 0) {
	  process_packet(&pkt);
	}
      }
      pos = 0;
    } else if (pos < sizeof(line_buf) - 1) {
      line_buf[pos++] = c;
    } else {
      pos = 0;
    }
  }
  return G_SOURCE_CONTINUE;
}

static void on_activate(GtkApplication *app, gpointer user_data) {

  (void)user_data;

  GtkWidget *window = gtk_application_window_new(app);
  gtk_window_set_title(GTK_WINDOW(window), "Antenna Status");
  gtk_window_set_default_size(GTK_WINDOW(window), 350, 160);
  GtkWidget *vbox = gtk_box_new(GTK_ORIENTATION_VERTICAL, 6);
  gtk_widget_set_margin_top(vbox, 8);
  gtk_widget_set_margin_bottom(vbox, 8);
  gtk_widget_set_margin_start(vbox, 8);
  gtk_widget_set_margin_end(vbox, 8);
  const char *titles[] = {"Bus Link:", "Band:", "Antenna:", "Stack match:"};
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
  fd_bm5 = open(DEVICE_BM5, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_bm5 < 0) {
    perror("Can't open BM5 device");
    exit(EXIT_FAILURE);
  }
  setup_tty(fd_bm5, B57600);
  g_unix_fd_add(fd_bm5, G_IO_IN | G_IO_ERR | G_IO_HUP, on_bm5_data_ready, NULL);
  g_timeout_add(2250, on_heartbeat_tick, NULL); // 2.25s ShackLAN heartbeat
  // Query BM5 antenna names ($4D) on startup
  char init_query[32];
  snprintf(init_query, sizeof(init_query), "[R%02XT4DH00]\r", bm5_unit_addr);
  send_bm5_raw(init_query);
  gtk_window_present(GTK_WINDOW(window));
}

int main(int argc, char *argv[]) {

  GtkApplication *app = gtk_application_new("org.hamradio.bandmaster5", G_APPLICATION_DEFAULT_FLAGS);

  g_signal_connect(app, "activate", G_CALLBACK(on_activate), NULL);
  int status = g_application_run(G_APPLICATION(app), argc, argv);
  if (fd_bm5 >= 0) close(fd_bm5);
  if (fd_relay >= 0) close(fd_relay);
  g_object_unref(app);
  return status;
}
