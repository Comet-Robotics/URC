# Documentation for Radio

If you cannot figure this out, please reach out to me via LinkedIn: https://www.linkedin.com/in/hkgr/ but please try and figure it out yourself before contacting me.

Use PlatformIO extension with VS Code for development.

For 2-way communication on 433MHz (specifically with the RFM9x 433MHz chip from Adafruit). You must modify Radio.cpp if you with to change the module to something else.

The whole idea of this is that radio communication is an unreliable form of data transmission. Data can get dropped/get corrupted, so we need some method to ensure data is received properly. If you have taken computer networks, think of how encapsulation works in that class.

Please note that much of this code is untested as we do not have proper hardware setup. Some code (especially PacketUDP stuff) is incomplete. To complete this project, please ensure that data is transmitted correctly using the built-in Radio.hpp (see main.cpp for reference).

Once you can verify the Radio.hpp/cpp part works with both send and receive, you can work on implementing PacketUDP.

Do not modify the Frame packet size without careful consideration on what you are doing. We can only transmit 255 bytes at a time anyways.

# Radio.hpp

## How it works
Unlike just using RadioLib by itself, this allows you to transmit data that exceeds 255 bytes in length. It breaks the data down into 255-byte Frames, which are sent over RadioLib over the air. On receive, individual Frames are reassembled back into a complete bytestream.

### Info on Frames (Frame.hpp)
Data is encapsulated into Frames. They contain a block number, a frame count, and the actual payload. They are to be used by the Radio.hpp/cpp files for data transmission internally. You do not need to worry about these unless you want an understanding of how it works (or if it needs fixing).
- **block number**: when a single block of data is broken down into multiple frames, they all share the same frame number so we know that they belong together
- **frame count**: how many frames corresponding to the current block number still need to be received. once it reaches 0, that means we received all the frames associated with the current block number

## Setup

To establish a connection, we need to know the following pins:
PIN_CHIP_SEL, PIN_IRQ, PIN_RST, sckPin, misoPin, mosiPin

This is how we communicate with the module.

To set up the radio module, we can do the following in the setup() function:
```cpp
radio = new Radio(PIN_CHIP_SEL, PIN_IRQ, PIN_RST, SPI, 18, 16, 19, CALLSIGN, IS_MASTER);
radio->init();
```

## Info on using this class
### `Radio(uint32_t chipSelectPin, uint32_t irqPin, uint32_t rstPin, SPIClassRP2040 &spi, pin_size_t sckPin, pin_size_t misoPin, pin_size_t mosiPin, const char *callsign, bool isMaster)`
- constructor for creating a radio object. only one instance per radio module (if you want to have it support multiple modules at once, you may need to modify the scripts)
- `chipSelectPin`: Pin for selecting radio module (used by RadioLib) (look up how the SPI protocol works if you don't understand this)
- `irqPin`: Interrupt request pin (used by RadioLib)
- `rstPin`: used by RadioLib  (look up how the SPI protocol works if you don't understand this)
- `spi`: a reference to the Arduino SPI object, pass the built-in object SPI from `<SPI.h>` normally
- `sckPin`: used by RadioLib (look up how the SPI protocol works if you don't understand this)
- `misoPin`: used by RadioLib (look up how the SPI protocol works if you don't understand this)
- `mosiPin`: used by RadioLib (look up how the SPI protocol works if you don't understand this)
- `callsign`: your amateur radio callsign - please note you must have an FCC amateur radio license to legally transmit under this module - using someone else's callsign or transmitting when not authorized is illegal and can potentially carry a $10,000 fine
> [!WARNING]
> Ensure that the string you pass is exactly 6 characters long (excluding the null terminator). If your callsign is shorter, put the appropriate amount of spaces at the end of the callsign to make it the correct length. For example, K5UTD should be inputted as "K5UTD ".
- `isMaster`: this radio system uses a master/slave system. setting master to `true` will make this module "in-charge"

### `bool init()`
- initialize radio module and get it ready for sending data - must be dont to send/receive data
- RETURNS: `true` on successful initialization, or `false` on failed initialization

### `bool sendData(uint8_t *data, size_t size)`
- send a bytestream of uint8_ts over radio
- RETURNS: `true` when transmitted (true does not mean it was received successfully by the other module), or `false` if we could not TX

### `bool sendData(const char *msg)`
- send a c string over radio (gets converted to a bytestream)
- RETURNS: `true` when transmitted (true does not mean it was received successfully by the other module), or `false` if we could not TX

### `std::vector<uint8_t> Radio::receiveData()`
- receive a bytestream of data

# PacketUDP.hpp

This is incomplete. The idea is we can send these packets over the Radio.hpp module after converting it to a bytestream. UDP should not be concerned with any guarentees, but should support some form of checksum to ensure that the data received was not corrupted.
