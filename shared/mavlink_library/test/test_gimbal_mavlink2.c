/*
 * Host test of the gimbal's C2000 MAVLink library (MAVLink1 + MAVLink2 framing).
 *
 * The TI C2000 has 16-bit chars, so the library packs two payload bytes into each
 * 16-bit word. This test runs the same code on a PC by making uint8_t and int8_t
 * 16 bits wide, as they are on the C2000. On a little-endian PC the packed payload
 * then sits in memory exactly as the bytes on the wire.
 *
 * Input (argv[1]): one frame per line as hex, made by frames.py with pymavlink.
 * Output (stdout): one "RX ..." line per frame the parser reports, and "TX <hex>"
 * lines for frames this library sends; frames.py checks them with pymavlink.
 *
 * Usage: test_gimbal_mavlink2 frames.txt
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* C2000 data model. __TMS320C28X__ stops protocol_c2000.h from typedef'ing uint64_t again. */
#define __TMS320C28X__ 1
#define uint8_t uint16_t
#define int8_t int16_t

#define MAVLINK_COMM_NUM_BUFFERS 1
#include "ardupilotmega/mavlink.h"

static void send_frame(const mavlink_message_t *msg)
{
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t n = mavlink_msg_to_send_buffer(buf, msg);
    uint16_t i;
    printf("TX ");
    for (i = 0; i < n; i++) {
        printf("%02x", (unsigned)(buf[i] & 0xFF));
    }
    printf("\n");
}

static void send_test_messages(const char *tag)
{
    mavlink_message_t msg;
    printf("SEND %s\n", tag);
    mavlink_msg_heartbeat_pack(1, MAV_COMP_ID_GIMBAL, &msg, MAV_TYPE_GIMBAL, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
    send_frame(&msg);
    /* joint_az = 0 and target fields at the end: MAVLink2 trims trailing zeros */
    mavlink_msg_gimbal_report_pack(1, MAV_COMP_ID_GIMBAL, &msg, 1, 1,
                                   0.01f, 0.001f, -0.002f, 0.003f, 0.1f, -0.2f, 9.8f, 0.05f, -0.25f, 0.0f);
    send_frame(&msg);
    mavlink_msg_gimbal_report_pack(1, MAV_COMP_ID_GIMBAL, &msg, 0, 0,
                                   0.01f, 0.001f, -0.002f, 0.003f, 0.1f, -0.2f, 9.8f, 0.05f, -0.25f, 0.0f);
    send_frame(&msg);
}

static int hexval(int ch)
{
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
    if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
    return -1;
}

static void report(const mavlink_message_t *m)
{
    printf("RX magic=%02x len=%u seq=%u sysid=%u compid=%u msgid=%lu",
           (unsigned)m->magic, (unsigned)m->len, (unsigned)m->seq, (unsigned)m->sysid,
           (unsigned)m->compid, (unsigned long)m->msgid);
    switch (m->msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT:
        printf(" type=%u autopilot=%u status=%u", (unsigned)mavlink_msg_heartbeat_get_type(m),
               (unsigned)mavlink_msg_heartbeat_get_autopilot(m),
               (unsigned)mavlink_msg_heartbeat_get_system_status(m));
        break;
    case MAVLINK_MSG_ID_GIMBAL_CONTROL: {
        mavlink_gimbal_control_t g;
        mavlink_msg_gimbal_control_decode(m, &g);
        printf(" tsys=%u tcomp=%u x=%.4f y=%.4f z=%.4f", (unsigned)g.target_system,
               (unsigned)g.target_component, g.demanded_rate_x, g.demanded_rate_y, g.demanded_rate_z);
        break;
    }
    case MAVLINK_MSG_ID_COMMAND_LONG: {
        mavlink_command_long_t c;
        mavlink_msg_command_long_decode(m, &c);
        printf(" cmd=%u tsys=%u tcomp=%u conf=%u p1=%.3f p7=%.3f", (unsigned)c.command,
               (unsigned)c.target_system, (unsigned)c.target_component, (unsigned)c.confirmation,
               c.param1, c.param7);
        break;
    }
    default:
        break;
    }
    printf("\n");
}

int main(int argc, char **argv)
{
    FILE *f;
    char line[2048];
    mavlink_message_t rx;
    mavlink_status_t st;

    if (argc != 2) {
        fprintf(stderr, "usage: %s frames.txt\n", argv[0]);
        return 2;
    }
    f = fopen(argv[1], "r");
    if (!f) {
        perror(argv[1]);
        return 2;
    }

    /* Before anything is heard the library must send MAVLink1. */
    send_test_messages("before");

    while (fgets(line, sizeof(line), f)) {
        size_t i;
        if (line[0] == '#' || line[0] == '\n') continue;
        if (strncmp(line, "SEND", 4) == 0) {
            line[strcspn(line, "\r\n")] = 0;
            send_test_messages(line + 5);
            continue;
        }
        for (i = 0; hexval(line[i]) >= 0 && hexval(line[i + 1]) >= 0; i += 2) {
            uint8_t c = (uint8_t)((hexval(line[i]) << 4) | hexval(line[i + 1]));
            if (mavlink_parse_char(MAVLINK_COMM_0, c, &rx, &st)) {
                report(&rx);
            }
        }
        printf("END flags=%02x\n", (unsigned)mavlink_get_channel_status(MAVLINK_COMM_0)->flags);
    }
    fclose(f);
    return 0;
}
