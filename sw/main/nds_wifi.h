// The other side of the DS's WiFi chip, for MiSTer's Main: an open access point named "MiSTer" between the DS's
// 802.11 frames and Ethernet, and the mailbox in DDR3 that carries the frames. It needs nothing of Main's, so the
// core's simulation runs the same code.
#pragma once
#include <cstdint>
#include <deque>
#include <functional>
#include <vector>

class NdsAccessPoint
{
public:
	typedef std::vector<uint8_t> Frame;

	// Called with each Ethernet frame the DS sends to the network
	std::function<void(const uint8_t *eth, int len)> to_net;

	uint64_t us = 0;            // the time in beacons

	void reset();
	void from_net(const uint8_t *eth, int len);
	void from_ds(const uint8_t *frame, int len);    // 802.11, without the checksum
	bool to_ds(Frame &frame);                       // the next frame for the DS, if there is one
	void beacon();
	bool idle() const { return queue.empty(); }
	bool joined() const { return state == JOINED; }

private:
	enum { STRANGER, KNOWN, JOINED } state = STRANGER;    // 802.11's states 1 to 3
	uint8_t ds[6] = {};
	uint16_t sequence = 0;
	std::deque<Frame> queue;

	Frame begin(int control, const uint8_t *to, const uint8_t *from);
	void announce(int control, const uint8_t *to);
	void refuse(int control, const uint8_t *to, int reason);
	void management(int subtype, const uint8_t *frame, int len);
};

// 64 KiB, which the core reads and writes in physical memory at 0x1FF00000. rtl/serial/nds_wifi.sv has its layout.
class NdsWifiMailbox
{
public:
	static const uint32_t ADDRESS = 0x1FF00000, SIZE = 0x10000;

	NdsAccessPoint ap;

	explicit NdsWifiMailbox(volatile void *memory) : mem((volatile uint32_t *)memory) {}
	void poll(uint64_t us);    // often, at least every few milliseconds; us: any clock that counts microseconds

private:
	volatile uint32_t *mem;
	int number = -1;                       // the start number that was answered
	uint8_t written = 0, read = 0;
	uint64_t next_beacon = 0;
};
