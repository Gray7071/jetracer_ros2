// Serial protocol implementation
#include <jetracer/serial_protocol.hpp>
#include <cstring>

namespace jetracer::serial {

// Frame decode state machine
static uint8_t rx_buf[64];
static uint8_t rx_idx = 0;
static bool synced = false;
static uint8_t expected_len = 0;

std::vector<uint8_t> encodeFrame(Command cmd, const uint8_t* data, uint8_t len) {
  std::vector<uint8_t> frame;
  frame.reserve(5 + len);

  frame.push_back(FRAME_HEADER_H);
  frame.push_back(FRAME_HEADER_L);
  frame.push_back(len);
  frame.push_back(static_cast<uint8_t>(cmd));

  for (uint8_t i = 0; i < len; ++i)
    frame.push_back(data[i]);

  // Checksum over LENGTH + CMD + DATA
  uint8_t cs = checksum(&frame[2], 2 + len);
  frame.push_back(cs);

  return frame;
}

bool decodeFrame(uint8_t byte, Command& cmd, std::vector<uint8_t>& data) {
  if (!synced) {
    // Wait for header
    if (rx_idx == 0 && byte == FRAME_HEADER_H) {
      rx_buf[rx_idx++] = byte;
    } else if (rx_idx == 1 && byte == FRAME_HEADER_L) {
      rx_buf[rx_idx++] = byte;
      synced = true;
    } else {
      rx_idx = 0;
    }
    return false;
  }

  if (rx_idx == 2) {
    if (byte > 60) {  // Invalid length
      synced = false;
      rx_idx = 0;
      return false;
    }
    expected_len = byte;
  }

  rx_buf[rx_idx++] = byte;

  // Header(2) + Length(1) + Cmd(1) + Data(N) + Checksum(1)
  uint8_t total_len = 2 + 1 + 1 + expected_len + 1;
  if (rx_idx >= total_len) {
    // Validate checksum
    uint8_t cs = checksum(&rx_buf[2], 2 + expected_len);
    if (cs == rx_buf[total_len - 1]) {
      cmd = static_cast<Command>(rx_buf[3]);
      data.assign(rx_buf + 4, rx_buf + 4 + expected_len);
    }
    // Reset for next frame
    synced = false;
    rx_idx = 0;
    return cs == rx_buf[total_len - 1];
  }

  return false;
}

}  // namespace jetracer::serial
