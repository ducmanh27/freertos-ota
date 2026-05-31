#include "ota_parser.h"
#include <string.h>

void OtaParser_Init(OtaParser_t *parser) {
    if (parser == NULL) return;
    parser->state = WAIT_SOF;
    parser->frame_len = 0;
    parser->state_byte_count = 0;
}

bool OtaParser_FeedByte(OtaParser_t *parser, uint8_t rx_byte, OtaFrame_t *out_frame) {
    if (parser == NULL || out_frame == NULL) return false;

    switch (parser->state) {
    case WAIT_SOF:
        if (rx_byte != OTA_FRAME_SOF_BYTE) return false;
        parser->frame_len = 0;
        parser->state_byte_count = 0;
        parser->frame_buffer[parser->frame_len++] = rx_byte;
        parser->state = WAIT_CMD;
        break;

    case WAIT_CMD:
        if (!OTA_IsValidCommand(rx_byte)) {
            parser->state = WAIT_SOF;
            return false;
        }
        parser->frame_buffer[parser->frame_len++] = rx_byte;
        parser->state_byte_count = 0;
        parser->state = WAIT_SEQ;
        break;

    case WAIT_SEQ:
        parser->frame_buffer[parser->frame_len++] = rx_byte;
        parser->state_byte_count++;
        if (parser->state_byte_count == OTA_FRAME_SEQUENCE_LEN) {
            parser->parsed_sequence = ((uint16_t)parser->frame_buffer[OTA_FRAME_SEQUENCE_INDEX] << 8) |
                                                 parser->frame_buffer[OTA_FRAME_SEQUENCE_INDEX + 1];
            parser->state_byte_count = 0;
            parser->state = WAIT_LEN;
        }
        break;

    case WAIT_LEN:
        parser->frame_buffer[parser->frame_len++] = rx_byte;
        parser->state_byte_count++;
        if (parser->state_byte_count == OTA_FRAME_LENGTH_LEN) {
            parser->parsed_payload_len = ((uint16_t)parser->frame_buffer[OTA_FRAME_LENGTH_INDEX] << 8) |
                                                    parser->frame_buffer[OTA_FRAME_LENGTH_INDEX + 1];

            if (parser->parsed_payload_len > OTA_FRAME_PAYLOAD_MAX) {
                parser->state = WAIT_SOF;
            } else if (parser->parsed_payload_len == 0) {
                parser->state_byte_count = 0;
                parser->state = WAIT_CRC;
            } else {
                parser->state = WAIT_PAYLOAD;
            }
        }
        break;

    case WAIT_PAYLOAD:
        parser->frame_buffer[parser->frame_len++] = rx_byte;
        uint16_t collected = parser->frame_len - (OTA_FRAME_SOF_LEN + OTA_FRAME_COMMAND_LEN +
                                                  OTA_FRAME_SEQUENCE_LEN + OTA_FRAME_LENGTH_LEN);
        if (collected == parser->parsed_payload_len) {
            parser->state_byte_count = 0;
            parser->state = WAIT_CRC;
        }
        break;

    case WAIT_CRC:
        parser->frame_buffer[parser->frame_len++] = rx_byte;
        parser->state_byte_count++;
        if (parser->state_byte_count == OTA_FRAME_CRC16_LEN) {
            parser->parsed_crc16 = ((uint16_t)parser->frame_buffer[parser->frame_len - 2] << 8) |
                                               parser->frame_buffer[parser->frame_len - 1];

            uint16_t crc_calc_len = OTA_FRAME_COMMAND_LEN + OTA_FRAME_SEQUENCE_LEN +
                                    OTA_FRAME_LENGTH_LEN + parser->parsed_payload_len;

            if (OTA_CheckCrc16(&parser->frame_buffer[OTA_FRAME_COMMAND_INDEX], crc_calc_len, parser->parsed_crc16)) {
                out_frame->start_of_frame = parser->frame_buffer[OTA_FRAME_SOF_INDEX];
                out_frame->command        = (OtaCmd_t)parser->frame_buffer[OTA_FRAME_COMMAND_INDEX];
                out_frame->sequence       = parser->parsed_sequence;
                out_frame->length         = parser->parsed_payload_len;
                if (parser->parsed_payload_len > 0) {
                    memcpy(out_frame->payload, &parser->frame_buffer[OTA_FRAME_PAYLOAD_INDEX], parser->parsed_payload_len);
                }
                out_frame->crc16 = parser->parsed_crc16;

                parser->state = WAIT_SOF;
                return true;
            } else {
                parser->state = WAIT_SOF;
            }
        }
        break;

    default:
        parser->state = WAIT_SOF;
        break;
    }
    return false;
}
