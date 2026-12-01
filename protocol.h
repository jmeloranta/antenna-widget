#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* =========================================================================
 * ShackLAN Protocol Constants (NetDefs.pas / v12 Spec)
 * ========================================================================= */
#define SL_ADDR_HOST         0x07
#define SL_ADDR_BROADCAST    0xFA
#define SL_BASE_SWITCH       0x20
#define SL_BASE_BM5          0x28
#define SL_BASE_RELAY_DRIVER 0x30
#define SL_BASE_FOUR_SQUARE  0x70
#define SL_BASE_STACK_MATCH  0x78
#define SL_BASE_DUAL_VERT    0x80
#define SL_BASE_SHARED_APEX  0x98
#define SL_BASE_RELAY_CTRL   0xA8
#define SL_BASE_STACK_MATCH2 0xB0

/* Commands */
#define SL_CMD_TEST_LINK          0x03
#define SL_CMD_SET_DEFAULTS       0x08
#define SL_CMD_SET_SIMPLE_ANT     0x09
#define SL_CMD_GET_SIMPLE_ANT     0x0A
#define SL_CMD_GET_ANT_CONFIG8    0x0B
#define SL_CMD_SET_ANT_CONFIG8    0x0C
#define SL_CMD_SET_RELAY_CONFIG   0x0E
#define SL_CMD_GET_RELAY_CONFIG   0x0F
#define SL_CMD_RADIO_BAND_ANT     0x13
#define SL_CMD_DUAL_RADIO_12      0x14
#define SL_CMD_DUAL_RADIO_34      0x15
#define SL_CMD_GET_VERSION        0x20
#define SL_CMD_GET_FREQ_SEGMENTS  0x22
#define SL_CMD_SET_FREQ_SEGMENT   0x23
#define SL_CMD_GET_SEGMENT_LIMITS 0x28
#define SL_CMD_SET_SEGMENT_LIMITS 0x29
#define SL_CMD_TEST_RELAYS        0x2C
#define SL_CMD_RADIO_ANTENNA      0x35
#define SL_CMD_RADIO_BAND         0x36
#define SL_CMD_SET_FOUR_SQUARE    0x40
#define SL_CMD_SET_STACK_MATCH    0x44
#define SL_CMD_SET_DUAL_VERTICALS 0x48
#define SL_CMD_SET_SHARED_APEX    0x4A
#define SL_CMD_GET_ANTENNA_NAME   0x4D
#define SL_CMD_SET_ANTENNA_NAME   0x4E
#define SL_CMD_SHOW_MACRO_NAME    0x4F
#define SL_CMD_SET_AUTO_MODE      0x53

/* Incoming Messages */
#define SL_MSG_FOUR_SQUARE        0x41
#define SL_MSG_STACK_MATCH        0x45
#define SL_MSG_DUAL_VERTICALS     0x49
#define SL_MSG_SHARED_APEX        0x4B
#define SL_MSG_PRODUCT_ID         0x87
#define SL_MSG_DEFAULTS_LOADED    0xA1
#define SL_MSG_SIMPLE_ANT_DATA    0xA2
#define SL_MSG_SIMPLE_ANT_UPDATED 0xA3
#define SL_MSG_COMPLEX_ANT_DATA   0xA4
#define SL_MSG_COMPLEX_ANT_UPD    0xA5
#define SL_MSG_RELAY_CONFIG       0xA6
#define SL_MSG_RELAY_CONFIG_UPD   0xA7
#define SL_MSG_DECODER_CONFIG     0xA8
#define SL_MSG_SEGMENT_DATA       0xB0
#define SL_MSG_SEGMENT_DATA_UPD   0xB1
#define SL_MSG_RELAY_STATUS       0xC1
#define SL_MSG_BM5_STATUS         0xC4
#define SL_MSG_VERSION            0xCB
#define SL_MSG_ANTENNA_NAME       0xD1
#define SL_MSG_ANTENNA_NAME_UPD   0xD2
#define SL_MSG_INVALID_DATA       0xEE

/* StackMatch Bitmasks (PB-2 & PB-3) */
#define SL_SM_TOP    0x01
#define SL_SM_MID    0x02
#define SL_SM_TOPMID 0x03
#define SL_SM_BOT    0x04
#define SL_SM_TOPBOT 0x05
#define SL_SM_MIDBOT 0x06
#define SL_SM_ALL    0x05
#define SL_SM_ALL_3  0x07
#define SL_SM_AUX    0x08
#define SL_SM_PHASE  0x10

/* Array & Buffer Dimensions */
#define SL_MAX_RADIOS   4
#define SL_MAX_BANDS    12
#define SL_MAX_ANTENNAS 12
#define SL_MAX_OPTIONS  8
#define SL_MAX_SEGMENTS 8
#define SL_MAX_RELAYS   16
#define SL_MAX_UNITS    6

#define SL_FW_LEN       64
#define SL_LABEL_LEN    16
#define SL_PORT_LEN     512
#define SL_LOG_LEN      512
#define SL_PKT_LEN      256
#define SL_DATA_LEN     64
#define SL_SEEN_MAX     32
#define SL_STR_LEN      32
#define SL_PB2_COUNT    5
#define SL_PB3_COUNT    8
#define SL_SQ4_COUNT    5
#define SL_DV_COUNT     4
#define SL_SAL_DIRS     8
#define SL_SAL_MODES    3
#define SL_TWO          2
#define SL_THREE        3
#define SL_TEN          10
#define SL_ELEVEN       11

typedef enum {
    SL_LINK_DISCONNECTED = 0,
    SL_LINK_CONNECTING,
    SL_LINK_OK,
    SL_LINK_TIMEOUT
} SlLinkStatus;

typedef struct {
    int      band;
    int      radio_band;
    uint16_t ant_mask;
    uint16_t rx_mask;
    uint16_t freq_khz;
    bool     auto_mode;
    uint16_t last_mask[SL_MAX_BANDS + 1];
} SlRadioState;

typedef struct {
    int          fd;
    bool         legacy_baud;
    SlLinkStatus link_status;
    uint32_t     link_timeout_ms;
    uint32_t     ping_accum_ms;
    uint32_t     macro_accum_ms;

    int          current_radio;
    uint8_t      bm5_unit;
    uint8_t      pb2_unit;
    uint8_t      pb3_unit;
    uint8_t      sq4_unit;
    uint8_t      sal_unit;
    uint8_t      dv_unit;
    uint8_t      rc16_unit;
    bool         macro_mode;

    SlRadioState radios[SL_MAX_RADIOS + 1];
    uint16_t     relay_mask;
    uint8_t      pb2_status[SL_MAX_UNITS + 1];
    uint8_t      pb3_status[SL_MAX_UNITS + 1];
    uint8_t      sq4_status[SL_MAX_UNITS + 1];
    uint8_t      dv_status[SL_MAX_UNITS + 1];
    uint8_t      sal_mode[SL_MAX_UNITS + 1];
    uint8_t      sal_heading[SL_MAX_UNITS + 1];
    uint8_t      sal_learned_addr;

    char         fw_version[SL_FW_LEN];
    char         ant_labels[SL_MAX_ANTENNAS][SL_LABEL_LEN];

    /* EEPROM Caches */
    uint8_t      simple_table[SL_MAX_BANDS + 1];
    uint8_t      complex_table[SL_MAX_RADIOS + 1][SL_MAX_BANDS + 1][SL_MAX_OPTIONS];
    uint16_t     bm5_slot_relays[SL_MAX_ANTENNAS + 1];
    uint16_t     relay_matrix[SL_MAX_RADIOS + 1][SL_MAX_BANDS + 1][SL_MAX_OPTIONS];
    uint16_t     seg_lower[SL_MAX_SEGMENTS + 1];
    uint16_t     seg_upper[SL_MAX_SEGMENTS + 1];
} SlBusState;

typedef struct {
    void (*on_state_changed)(void *user_data);
    void (*on_link_changed)(SlLinkStatus status, void *user_data);
    void (*on_log)(const char *msg, void *user_data);
    void (*on_packet)(uint8_t src, uint8_t cmd, const uint8_t *payload, size_t len, void *user_data);
} SlCallbacks;

extern const char *SL_BAND_NAMES[SL_MAX_BANDS + 1];
extern SlBusState sl_state;

/* Lifecycle & Transport */
void   sl_init(const SlCallbacks *cbs, void *user_data);
size_t sl_enumerate_ports(char entries[][SL_PORT_LEN], size_t max_entries, const char *saved_port, size_t *selected_idx);
int    sl_connect(const char *port_selection, bool legacy_9600);
void   sl_disconnect(void);
void   sl_set_baud(bool legacy_9600);
void   sl_feed_rx(const uint8_t *buf, size_t len);
void   sl_tick(uint32_t elapsed_ms);

/* High-Level ShackLAN Operations */
void sl_query_bm5_info(void);
void sl_send_radio_state(void);
void sl_set_radio_band(uint8_t radio, uint8_t band);
void sl_set_auto_mode(uint8_t radio);
void sl_set_stack_match2(uint8_t cmd_byte);
void sl_set_stack_match3(uint8_t cmd_byte);
void sl_set_four_square(uint8_t dir);
void sl_set_dual_verticals(uint8_t dir);
void sl_set_shared_apex(uint8_t val);
void sl_send_macro_name(uint8_t radio);

/* EEPROM Configuration Commands */
void sl_read_simple_table(void);
void sl_write_simple_table(const uint8_t table[SL_MAX_BANDS + 1]);
void sl_read_complex_table(uint8_t radio, uint8_t band);
void sl_write_complex_table(uint8_t radio, uint8_t band, const uint8_t opts[SL_MAX_OPTIONS]);
void sl_write_antenna_names(void);
void sl_read_bm5_relays(void);
void sl_write_bm5_relays(void);
void sl_read_rc16_relays(uint8_t radio, uint8_t band);
void sl_write_rc16_relays(uint8_t radio, uint8_t band);
void sl_test_relays(bool is_bm5, uint16_t mask);
void sl_read_segments(void);
void sl_write_segment(uint8_t seg, uint16_t lower_khz, uint16_t upper_khz);

#endif /* PROTOCOL_H */

