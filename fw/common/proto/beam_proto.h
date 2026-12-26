/*
 * Beam inter-processor protocol v1 -- shared by fw/rp2350, fw/esp32 and fw/vision.
 *
 * Physical: UART 8N1, no flow control.
 *   LINK_ESP : RP2350 UART1 (GPIO38/39) <-> ESP32 UART1, 921600 Bd (3 Mbaud during firmware transfer)
 *   LINK_VIS : RP2350 UART0 (GPIO0/1) <-> Luckfox UART, 921600 Bd (3 Mbaud during firmware transfer)
 *   (RP2350 UART instances and pins: fw/common/board/pin_config.h)
 * Frame on the wire:  COBS( hdr | body | crc16 ) 0x00
 *   hdr   = { u8 type, u8 seq }               seq increments per sent frame (loss detection)
 *   crc16 = CRC-16/CCITT-FALSE over hdr|body, little-endian
 * Bodies are packed little-endian structs; max body 248 bytes. Unknown types are ignored, so
 * new message types can be added without breaking older peers. All angles are centi-degrees.
 *
 * Privacy: the vision link carries numbers only. There is no message type that can carry pixels,
 * embeddings or face crops in either direction; the RP2350 drops any frame on LINK_VIS whose
 * type is not listed here, and never forwards LINK_VIS frames to the ESP32 verbatim.
 * Firmware images for the Luckfox travel ESP32 -> RP2350 -> Luckfox and must carry an Ed25519
 * signature that the Luckfox checks against its built-in key before installing.
 */
#ifndef BEAM_PROTO_H
#define BEAM_PROTO_H

#include <stdint.h>

#define BEAM_PROTO_VERSION 1
#define BEAM_MAX_BODY 248
#define BEAM_PACKED __attribute__((packed))

/* ------------------------------------------------------------------ message types */
enum beam_msg_type {
    /* common */
    MSG_HELLO = 0x01,          /* both ways at boot and every 2 s until answered */
    MSG_ACK = 0x02,
    MSG_LOG = 0x03,            /* utf-8 text, diagnostics only */
    MSG_FW_BEGIN = 0x08,       /* chunked firmware transfer (see beam_fw_*) */
    MSG_FW_CHUNK = 0x09,
    MSG_FW_END = 0x0A,
    MSG_FW_STATUS = 0x0B,

    /* LINK_VIS, Luckfox -> RP2350 */
    MSG_VIS_TRACK = 0x20,      /* 30 Hz, one per processed frame */
    MSG_VIS_STATUS = 0x21,     /* 1 Hz */
    MSG_VIS_ENROL = 0x22,      /* enrolment progress */
    /* LINK_VIS, RP2350 -> Luckfox */
    MSG_VIS_CMD = 0x28,
    MSG_VIS_HEAD = 0x29,       /* 100 Hz head pan/tilt (+ rates) for motion-aware tracking */

    /* LINK_ESP, ESP32 -> RP2350 */
    MSG_ESP_AUDIO = 0x40,      /* A2DP/AVRCP state, sent on change and at 1 Hz */
    MSG_ESP_SETTINGS = 0x41,   /* full settings block, on change and after HELLO */
    MSG_ESP_CMD = 0x42,
    /* LINK_ESP, RP2350 -> ESP32 */
    MSG_RP_STATUS = 0x50,      /* 4 Hz */
    MSG_RP_EVENT = 0x51,       /* buttons, state changes, faults */
};

/* ------------------------------------------------------------------ common */
typedef struct BEAM_PACKED {
    uint8_t proto;             /* BEAM_PROTO_VERSION */
    uint8_t role;              /* 1 RP2350, 2 ESP32, 3 vision */
    uint16_t fw_major, fw_minor, fw_patch;
    uint32_t build_id;         /* first 4 bytes of the image SHA-256 */
    uint8_t slot;              /* running A/B slot */
} beam_hello_t;

typedef struct BEAM_PACKED {
    uint8_t type, seq, status; /* status 0 = ok */
} beam_ack_t;

enum beam_fw_target { FW_T_RP2350 = 1, FW_T_VISION_APP = 2, FW_T_VISION_MODELS = 3 };
typedef struct BEAM_PACKED {
    uint8_t target;
    uint32_t size;
    uint8_t sha256[32];
    uint8_t sig[64];           /* Ed25519 over sha256 (vision); RP2350 uses its own boot signing */
    uint16_t chunk;            /* body bytes per chunk, <= 240 */
} beam_fw_begin_t;
typedef struct BEAM_PACKED {
    uint32_t offset;
    uint8_t data[240];         /* actual length = frame body length - 4 */
} beam_fw_chunk_t;
typedef struct BEAM_PACKED {
    uint8_t target, state;     /* 0 idle 1 receiving 2 verifying 3 ok-reboot 4 error */
    uint32_t next_offset;      /* resume point / flow control: sender waits for this */
    uint8_t err;
} beam_fw_status_t;

/* ------------------------------------------------------------------ vision */
enum beam_vis_state {
    VIS_ST_BOOT = 0,
    VIS_ST_NOBODY = 1,         /* no person in view */
    VIS_ST_OWNER_FACE = 2,     /* owner identified on this frame */
    VIS_ST_OWNER_TRACK = 3,    /* owner carried by the tracker (no face match this frame) */
    VIS_ST_OWNER_LOST = 4,     /* owner track ended < 10 s ago; others may be visible */
    VIS_ST_OTHERS = 5,         /* only non-owners visible */
    VIS_ST_PRIVACY = 6,        /* camera off */
    VIS_ST_ENROL = 7,
    VIS_ST_NO_OWNER = 8,       /* nobody enrolled yet */
    VIS_ST_FAULT = 9,
};
enum beam_vis_flags {
    VIS_F_IR_ON = 1 << 0,     /* frame was taken with IR on */
    VIS_F_DARK = 1 << 1,      /* scene too dark: request IR */
    VIS_F_MULTI = 1 << 2,
    VIS_F_FACING = 1 << 3,     /* owner looks roughly at Beam (|yaw|,|pitch| < 20 deg) */
    VIS_F_FROM_BODY = 1 << 4,  /* bearing from the body box (face not visible) */
};
typedef struct BEAM_PACKED {
    uint16_t frame;
    uint16_t age_us_div8;      /* capture -> send, units of 8 us (max 524 ms) */
    uint8_t state, flags;
    int16_t az_cdeg;           /* owner bearing re camera boresight, +left, centi-degrees */
    int16_t el_cdeg;           /* +up in the camera's own frame (detections are mapped back from the
                                  rotated detection image, so the RP2350 does all mount geometry) */
    uint16_t dist_mm;          /* 0 = unknown */
    uint8_t dist_q;            /* distance quality 0..255 */
    uint8_t id_q;              /* identity confidence 0..255 (track-carried decays) */
    uint16_t face_h_cdeg;      /* face height as an angle (ear offset, distance sanity) */
    int8_t yaw_deg, pitch_deg; /* head pose from landmarks */
    uint8_t n_people;
    uint8_t reserved;
} beam_vis_track_t;

typedef struct BEAM_PACKED {
    uint8_t fps_x4;
    uint8_t npu_load;          /* % */
    int8_t soc_temp_c;
    uint8_t enrolled;          /* number of stored owner embeddings */
    uint8_t cam_ok, ir_mode;
    uint16_t lux_est;          /* from AE gain/exposure */
} beam_vis_status_t;

typedef struct BEAM_PACKED {
    uint8_t phase;             /* 0 idle 1 collecting 2 done 3 failed */
    uint8_t shots, shots_needed;
    uint8_t hint;              /* 0 none 1 come closer 2 face Beam 3 too dark 4 several people */
} beam_vis_enrol_t;

enum beam_vis_cmd {
    VIS_CMD_RUN = 1, VIS_CMD_PRIVACY = 2, VIS_CMD_ENROL_START = 3, VIS_CMD_ENROL_CANCEL = 4,
    VIS_CMD_FORGET_OWNER = 5, VIS_CMD_SET_MOUNT = 6, VIS_CMD_SET_IR = 7, VIS_CMD_REBOOT = 8,
    VIS_CMD_SHUTDOWN = 9,
};
typedef struct BEAM_PACKED {
    uint8_t cmd;
    uint8_t arg;               /* SET_MOUNT: 0 upright 1 inverted; SET_IR: 0 auto 1 off 2 on */
} beam_vis_cmd_t;

typedef struct BEAM_PACKED {
    int16_t pan_cdeg, tilt_cdeg;
    int16_t pan_rate_cdps, tilt_rate_cdps;
    uint8_t moving;
    uint8_t ir_on;             /* the RP2350 drives IR_EN (after VIS_F_DARK, never in privacy) */
    uint8_t rot_quadrant;      /* image rotation the Luckfox applies before detection (mount) */
} beam_vis_head_t;

/* ------------------------------------------------------------------ ESP32 */
enum beam_audio_flags {
    AUD_F_CONNECTED = 1 << 0, AUD_F_STREAMING = 1 << 1, AUD_F_PAIRING = 1 << 2,
    AUD_F_ABS_VOL = 1 << 3,    /* source supports AVRCP absolute volume */
};
typedef struct BEAM_PACKED {
    uint8_t flags;
    uint8_t avrcp_vol;         /* 0..127 */
    uint32_t sample_rate;      /* 44100 / 48000 */
    uint16_t esp_delay_ms;     /* ESP-side buffering (for the A2DP delay report) */
    char peer_name[24];
} beam_esp_audio_t;

enum beam_mount { MOUNT_AUTO = 0, MOUNT_DESK = 1, MOUNT_CORNER = 2, MOUNT_WALL = 3 };
/* Ultrasound exposure caps at the listener's head (dB SPL at 40 kHz): normal 120, boost 130 (reverts after each session), hard ceiling 135 that no
 * setting can exceed. See "Ultrasound level" in the README. */
#define BEAM_US_DEFAULT_DB 120
#define BEAM_US_BOOST_DB   130
#define BEAM_US_CEILING_DB 135

typedef struct BEAM_PACKED {
    uint8_t version;
    uint8_t vol_cap_pct;       /* 0..100 % of max output */
    uint8_t night_mode;        /* lower cap, LEDs off, slower motion */
    uint8_t privacy;           /* camera off -> head holds */
    int16_t aim_az_cdeg;       /* user beam offset */
    int16_t aim_el_cdeg;
    uint8_t mount;             /* beam_mount */
    uint8_t clarity;           /* 0 loud (k=1.25) .. 2 clear (k=3); default 1 (k=2) */
    uint8_t us_limit_db;       /* normal ultrasound cap at the listener, dB SPL (default 120) */
    uint8_t led_level;         /* 0..255 */
    uint8_t us_boost_db;       /* "boost" cap for TV/YouTube, dB SPL (default 130) */
    uint8_t boost_on;          /* 1 = boost active; RP2350 clears it after 10 min of silence */
    uint8_t reserved[4];
} beam_esp_settings_t;

enum beam_esp_cmd {
    ESP_CMD_ENROL_START = 1, ESP_CMD_ENROL_CANCEL = 2, ESP_CMD_FORGET_OWNER = 3,
    ESP_CMD_IDENTIFY = 4,      /* nod the head + LED blink */
    ESP_CMD_CAL_SWEEP = 5,     /* carrier sweep 36..44 kHz measuring array current */
    ESP_CMD_TEST_TONE = 6,
    ESP_CMD_REBOOT = 7, ESP_CMD_FACTORY_RESET = 8,
    ESP_CMD_MOTOR_CAL = 9,     /* electrical alignment of both motors (the head moves about 65 deg and back) */
    ESP_CMD_AIM_CAL = 10,      /* zero and direction of both axes, by hand: arg[0] = beam_aim_cal_step */
};
/* Aim calibration (first run, after the motor calibration; the unit stands upright on a table):
 *   START  the motors are released so the head turns freely
 *   ZERO   the person holds the head straight ahead and level: both raw encoder angles are taken
 *   SIGN   the person has turned the head to ITS left and up, 20..60 deg each: the direction in which
 *          each encoder moved becomes that axis' positive direction; zero and sign are stored and the
 *          head drives back to straight ahead as the visible check
 *   CANCEL back to normal without storing
 * Every step is answered with EV_CAL. */
enum beam_aim_cal_step { AIM_CAL_CANCEL = 0, AIM_CAL_START = 1, AIM_CAL_ZERO = 2, AIM_CAL_SIGN = 3 };
typedef struct BEAM_PACKED {
    uint8_t cmd;
    uint8_t arg[3];
} beam_esp_cmd_t;

enum beam_sys_state {
    SYS_BOOT = 0, SYS_SETUP = 1, SYS_IDLE = 2, SYS_PAIRING = 3, SYS_PLAYING = 4,
    SYS_ENROL = 5, SYS_PRIVACY = 6, SYS_FAULT = 7, SYS_UPDATE = 8, SYS_STANDBY = 9,
};
enum beam_track_state { TRK_OFF = 0, TRK_FOLLOW = 1, TRK_HOLD = 2, TRK_SEARCH = 3, TRK_PARKED = 4 };
typedef struct BEAM_PACKED {
    uint8_t sys_state, track_state;
    uint8_t vis_state, vis_id_q;
    int16_t pan_cdeg, tilt_cdeg;
    uint16_t owner_dist_mm;
    uint16_t vbus_mv;
    uint8_t pd_contract_v;     /* 5/9/12/15/20 */
    uint8_t array_w_x10;       /* array power, 0.1 W */
    uint8_t us_db_est;         /* estimated ultrasound SPL at the listener */
    uint8_t out_gain_db_neg;   /* exposure limiter reduction, dB */
    uint16_t fault_bits;
    uint16_t pipeline_latency_us_div16;  /* RP2350 audio latency for the A2DP delay report */
    int8_t temp_c;
    uint8_t enrol_shots;
    uint8_t mount_detected;    /* 0 upright 1 inverted 2 wall (pan axis horizontal) */
} beam_rp_status_t;

enum beam_event {
    EV_BTN_SHORT = 1, EV_BTN_LONG = 2, EV_BTN_VERY_LONG = 3, EV_PAIRING_REQ = 4,
    EV_FAULT = 5, EV_STATE = 6, EV_ENROL_DONE = 7,
    EV_CAL = 8,                /* arg0 = what (beam_cal_what), arg1 = beam_cal_err bits (0 = ok), arg2 = beam_cal_flags */
};
enum beam_cal_what {           /* 1..3 = the beam_aim_cal_step that was done */
    CAL_W_STATUS = 0,          /* state only: after HELLO, at boot, after a cancel */
    CAL_W_MOTOR = 9,           /* result of ESP_CMD_MOTOR_CAL */
};
enum beam_cal_err {
    CAL_E_PAN_SMALL = 1 << 0, CAL_E_TILT_SMALL = 1 << 1,   /* moved under 10 deg */
    CAL_E_PAN_LARGE = 1 << 2, CAL_E_TILT_LARGE = 1 << 3,   /* moved over 120 deg */
    CAL_E_NOT_UPRIGHT = 1 << 4,                            /* the unit must stand upright for this */
    CAL_E_ENCODER = 1 << 5,                                /* an encoder does not answer */
    CAL_E_ORDER = 1 << 6,                                  /* step out of order */
    CAL_E_MOTOR = 1 << 7,                                  /* electrical alignment failed */
};
enum beam_cal_flags {
    CAL_F_PAN_ELEC = 1 << 0, CAL_F_TILT_ELEC = 1 << 1,     /* electrical alignment stored */
    CAL_F_PAN_AIM = 1 << 2, CAL_F_TILT_AIM = 1 << 3,       /* zero and direction stored */
    CAL_F_PAN_NEG = 1 << 4, CAL_F_TILT_NEG = 1 << 5,       /* stored mech_sign is -1 */
    CAL_F_ALL = CAL_F_PAN_ELEC | CAL_F_TILT_ELEC | CAL_F_PAN_AIM | CAL_F_TILT_AIM,
};
typedef struct BEAM_PACKED {
    uint8_t event;
    uint8_t arg0, arg1, arg2;
} beam_rp_event_t;

enum beam_fault {
    FLT_ARRAY_DRV = 1 << 0, FLT_MOTOR_DRV = 1 << 1, FLT_PAN_STALL = 1 << 2, FLT_TILT_STALL = 1 << 3,
    FLT_ENC_PAN = 1 << 4, FLT_ENC_TILT = 1 << 5, FLT_VBUS = 1 << 6, FLT_OVERTEMP = 1 << 7,
    FLT_VIS_LINK = 1 << 8, FLT_ESP_LINK = 1 << 9, FLT_ARRAY_OVERCURRENT = 1 << 10, FLT_ACCEL = 1 << 11,
};

#ifdef __cplusplus
static_assert(sizeof(beam_vis_track_t) == 20, "wire size");
static_assert(sizeof(beam_esp_settings_t) == 18, "wire size");
#else
_Static_assert(sizeof(beam_vis_track_t) == 20, "wire size");
_Static_assert(sizeof(beam_esp_settings_t) == 18, "wire size");
#endif

#endif
