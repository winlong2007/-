#ifndef __SERIAL_PORT_H__
#define __SERIAL_PORT_H__

#include <cstddef>
#include <cstdint>

#include "global/Struct.hpp"

class SerialPort {
public:
    explicit SerialPort();
    ~SerialPort();

    bool init();
    bool receive(CarData &cd);
    void send(VisionData &vd);
    void closePort();

private:
    bool writeFrame(const std::uint8_t *data, std::size_t size);
    void setBrate();
    int setBit();
    int fd_ = -1;
    int baudrate_;
    int databits_;
    int stopbits_;
    int parity_;
    std::uint32_t sequence_ = 0;
    unsigned char r_data_[4096];
    unsigned char t_data_[30];
};
#endif
