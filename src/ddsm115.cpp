#include "ddsm115_driver/ddsm115.hpp"

#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <linux/serial.h>
#include <stdexcept>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace ddsm115 {

// Protocol Constants
static const uint8_t PACKET_START = 0xAA;
static const uint8_t CMD_SET_MODE = 0x01;
// static const uint8_t CMD_POS = 0x02;
static const uint8_t CMD_VEL = 0x03;
static const uint8_t STATUS_TYPE = 0x81;

// Maxim CRC8 Table
static const uint8_t crc8_maxim_table[256] = {
    0x00, 0x5E, 0xBC, 0xE2, 0x61, 0x3F, 0xDD, 0x83, 0xC2, 0x9C, 0x7E, 0x20,
    0xA3, 0xFD, 0x1F, 0x41, 0x9D, 0xC3, 0x21, 0x7F, 0xFC, 0xA2, 0x40, 0x1E,
    0x5F, 0x01, 0xE3, 0xBD, 0x3E, 0x60, 0x82, 0xDC, 0x23, 0x7D, 0x9F, 0xC1,
    0x42, 0x1C, 0xFE, 0xA0, 0xE1, 0xBF, 0x5D, 0x03, 0x80, 0xDE, 0x3C, 0x62,
    0xBE, 0xE0, 0x02, 0x5C, 0xDF, 0x81, 0x63, 0x3D, 0x7C, 0x22, 0xC0, 0x9E,
    0x1D, 0x43, 0xA1, 0xFF, 0x46, 0x18, 0xFA, 0xA4, 0x27, 0x79, 0x9B, 0xC5,
    0x84, 0xDA, 0x38, 0x66, 0xE5, 0xBB, 0x59, 0x07, 0xDB, 0x85, 0x67, 0x39,
    0xBA, 0xE4, 0x06, 0x58, 0x19, 0x47, 0xA5, 0xFB, 0x78, 0x26, 0xC4, 0x9A,
    0x65, 0x3B, 0xD9, 0x87, 0x04, 0x5A, 0xB8, 0xE6, 0xA7, 0xF9, 0x1B, 0x45,
    0xC6, 0x98, 0x7A, 0x24, 0xF8, 0xA6, 0x44, 0x1A, 0x99, 0xC7, 0x25, 0x7B,
    0x3A, 0x64, 0x86, 0xD8, 0x5B, 0x05, 0xE7, 0xB9, 0x8C, 0xD2, 0x30, 0x6E,
    0xED, 0xB3, 0x51, 0x0F, 0x4E, 0x10, 0xF2, 0xAC, 0x2F, 0x71, 0x93, 0xCD,
    0x11, 0x4F, 0xAD, 0xF3, 0x70, 0x2E, 0xCC, 0x92, 0xD3, 0x8D, 0x6F, 0x31,
    0xB2, 0xEC, 0x0E, 0x50, 0xAF, 0xF1, 0x13, 0x4D, 0xCE, 0x90, 0x72, 0x2C,
    0x6D, 0x33, 0xD1, 0x8F, 0x0C, 0x52, 0xB0, 0xEE, 0x32, 0x6C, 0x8E, 0xD0,
    0x53, 0x0D, 0xEF, 0xB1, 0xF0, 0xAE, 0x4C, 0x12, 0x91, 0xCF, 0x2D, 0x73,
    0xCA, 0x94, 0x76, 0x28, 0xAB, 0xF5, 0x17, 0x49, 0x08, 0x56, 0xB4, 0xEA,
    0x69, 0x37, 0xD5, 0x8B, 0x57, 0x09, 0xEB, 0xB5, 0x36, 0x68, 0x8A, 0xD4,
    0x95, 0xCB, 0x29, 0x77, 0xF4, 0xAA, 0x48, 0x16, 0xE9, 0xB7, 0x55, 0x0B,
    0x88, 0xD6, 0x34, 0x6A, 0x2B, 0x75, 0x97, 0xC9, 0x4A, 0x14, 0xF6, 0xA8,
    0x74, 0x2A, 0xC8, 0x96, 0x15, 0x4B, 0xA9, 0xF7, 0xB6, 0xE8, 0x0A, 0x54,
    0xD7, 0x89, 0x6B, 0x35,
};

DDSM115::DDSM115(const std::string &device_path)
    : fd_(-1), device_path_(device_path) {
  configure_serial();
  // Clear any garbage
  rx_buffer_.clear();
  // Init status to zero
  memset(&latest_status_, 0, sizeof(latest_status_));
}

DDSM115::~DDSM115() { close(); }

void DDSM115::close() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

void DDSM115::configure_serial() {
  fd_ = open(device_path_.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
  if (fd_ < 0) {
    throw std::runtime_error("Error opening serial port: " + device_path_);
  }

  struct termios tty;
  if (tcgetattr(fd_, &tty) != 0) {
    close();
    throw std::runtime_error("Error from tcgetattr");
  }

  cfsetospeed(&tty, B115200);
  cfsetispeed(&tty, B115200);

  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8; // 8-bit chars
  tty.c_cflag |= (CLOCAL | CREAD);            // ignore modem controls
  tty.c_cflag &= ~(PARENB | PARODD);          // shut off parity
  tty.c_cflag &= ~CSTOPB;                     // 1 stop bit
  tty.c_cflag &= ~CRTSCTS;                    // no flow control

  tty.c_iflag = 0; // disable all input processing (raw mode) — clears ISTRIP, ICRNL, IGNCR, etc.

  tty.c_lflag = 0; // no signaling chars, no echo, no canonical processing
  tty.c_oflag = 0; // no remapping, no delays

  // Non-blocking read (we poll in get_feedback)
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    close();
    throw std::runtime_error("Error from tcsetattr");
  }
}

uint8_t DDSM115::crc8(const std::vector<uint8_t> &data) {
  uint8_t crc = 0;
  for (uint8_t b : data) {
    crc = crc8_maxim_table[crc ^ b];
  }
  return crc;
}

void DDSM115::write_packet(uint8_t type, const std::vector<uint8_t> &payload) {
  if (fd_ < 0)
    return;

  std::vector<uint8_t> packet;
  packet.reserve(3 + payload.size() + 1);

  packet.push_back(PACKET_START);
  packet.push_back(type);
  packet.push_back((uint8_t)payload.size());
  packet.insert(packet.end(), payload.begin(), payload.end());

  uint8_t crc = crc8(packet);
  packet.push_back(crc);

  ssize_t written = ::write(fd_, packet.data(), packet.size());
  if (written < (ssize_t)packet.size()) {
    std::cerr << "Warning: incomplete write to serial port." << std::endl;
  }
}

void DDSM115::set_mode(ControlMode mode) {
  std::vector<uint8_t> payload;
  payload.push_back((uint8_t)mode);
  write_packet(CMD_SET_MODE, payload);
}

void DDSM115::set_velocity(int16_t left_rpm, int16_t right_rpm) {
  std::vector<uint8_t> payload(4);
  // Little endian packing
  payload[0] = left_rpm & 0xFF;
  payload[1] = (left_rpm >> 8) & 0xFF;
  payload[2] = right_rpm & 0xFF;
  payload[3] = (right_rpm >> 8) & 0xFF;
  write_packet(CMD_VEL, payload);
}

bool DDSM115::get_feedback(Status &status) {
  if (fd_ < 0)
    return false;

  uint8_t buffer[256];
  ssize_t n = ::read(fd_, buffer, sizeof(buffer));
  if (n > 0) {
    rx_buffer_.insert(rx_buffer_.end(), buffer, buffer + n);
  }

  bool updated = false;

  // Process all complete packets in rx_buffer
  while (rx_buffer_.size() >= 4) { // Header (3) + CRC (1) min
    // Find Start Byte
    if (rx_buffer_[0] != PACKET_START) {
      rx_buffer_.erase(rx_buffer_.begin());
      continue;
    }

    uint8_t type = rx_buffer_[1];
    uint8_t len = rx_buffer_[2];

    // Check if we have enough bytes for full packet
    // Header(3) + Payload(len) + CRC(1)
    if (rx_buffer_.size() < (size_t)(3 + len + 1)) {
      break; // Wait for more data
    }

    // Verify CRC
    // CRC is over the entire packet up to CRC byte (according to odom_test:
    // crc(header+payload))
    // Actually odom_test: check_data = header + payload; calc_crc =
    // crc8(check_data)
    std::vector<uint8_t> packet_data(rx_buffer_.begin(),
                                     rx_buffer_.begin() + 3 + len);
    uint8_t received_crc = rx_buffer_[3 + len];
    uint8_t calculated_crc = crc8(packet_data);

    // Minimum payload: 4 × int16_t RPM fields = 8 bytes
    static constexpr uint8_t STATUS_MIN_LEN = 4 * sizeof(int16_t);

    if (calculated_crc == received_crc) {
      // Valid packet
      if (type == STATUS_TYPE && len >= STATUS_MIN_LEN) {
        const uint8_t *payload_ptr = rx_buffer_.data() + 3;
        std::memset(&latest_status_, 0, sizeof(Status));
        std::memcpy(&latest_status_, payload_ptr, std::min((size_t)len, sizeof(Status)));
        status = latest_status_;
        updated = true;
      } else {
        std::cerr << "Valid Packet but wrong type/len. Type: " << std::hex
                  << (int)type << " Len: " << (int)len << std::dec << std::endl;
      }
      // Consume packet
      rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + 3 + len + 1);
    } else {
      // CRC mismatch, remove start byte and retry
      // (This is a simple recovery strategy, maybe better to verify if it was a
      // coincidence)
      std::cerr << "CRC Error. Calc: " << std::hex << (int)calculated_crc << " Recv: " << (int)received_crc << std::dec << std::endl;
      rx_buffer_.erase(rx_buffer_.begin());
    }
  }

  return updated;
}

} // namespace ddsm115
