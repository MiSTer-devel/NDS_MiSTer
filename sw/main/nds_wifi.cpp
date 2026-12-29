#include "nds_wifi.h"
#include <cstring>

typedef NdsAccessPoint::Frame Frame;

static const char NAME[] = "MiSTer";
static const uint8_t AP[6] = {0x02, 'M', 'i', 'S', 'T', 'R'};    // 02: an address that no maker gave out
static const int CHANNEL = 7;
static const int INTERVAL = 100;        // between beacons, in units of 1024 us; they come at multiples of it
static const unsigned QUEUE = 32;

// 802.11's frame control, first byte
enum { ASSOC = 0x00, ASSOC_OK = 0x10, REASSOC = 0x20, REASSOC_OK = 0x30, PROBE = 0x40, PROBE_OK = 0x50, BEACON = 0x80,
	DISASSOC = 0xA0, AUTH = 0xB0, DEAUTH = 0xC0 };

// between an 802.11 header and the Ethernet type
static const uint8_t SNAP[6] = {0xAA, 0xAA, 0x03, 0x00, 0x00, 0x00};

static int get16(const uint8_t *p) { return p[0] | p[1] << 8; }
static void put16(Frame &f, int v) { f.push_back(v & 255); f.push_back(v >> 8 & 255); }
static void put(Frame &f, const uint8_t *p, int len) { f.insert(f.end(), p, p + len); }

// An information element of a management frame's body
static const uint8_t *element(const uint8_t *p, const uint8_t *end, int id)
{
	for (; end - p >= 2 && end - p >= 2 + p[1]; p += 2 + p[1]) if (p[0] == id) return p;
	return nullptr;
}

static bool our_name(const uint8_t *e) { return e && e[1] == strlen(NAME) && !memcmp(e + 2, NAME, e[1]); }

static void rates(Frame &f)
{
	static const uint8_t r[] = {1, 2, 0x82, 0x84};    // 1 and 2 Mbit/s, both needed to join
	put(f, r, sizeof r);
}

void NdsAccessPoint::reset()
{
	state = STRANGER;
	queue.clear();
}

bool NdsAccessPoint::to_ds(Frame &frame)
{
	if (queue.empty()) return false;
	frame.swap(queue.front());
	queue.pop_front();
	return true;
}

Frame NdsAccessPoint::begin(int control, const uint8_t *to, const uint8_t *from)
{
	Frame f;
	put16(f, control);
	put16(f, 0);
	put(f, to, 6);
	// from the network: the access point, then who sent it. Management: sender, then network, both ours
	put(f, AP, 6);
	put(f, from, 6);
	put16(f, sequence << 4);
	sequence = (sequence + 1) & 0xFFF;
	return f;
}

// A beacon, or the answer to a probe
void NdsAccessPoint::announce(int control, const uint8_t *to)
{
	Frame f = begin(control, to, AP);
	for (int i = 0; i < 64; i += 8) f.push_back(us >> i & 255);
	put16(f, INTERVAL);
	put16(f, 0x0001);                   // an access point, no encryption
	f.push_back(0);
	f.push_back(strlen(NAME));
	put(f, (const uint8_t *)NAME, strlen(NAME));
	rates(f);
	f.push_back(3);
	f.push_back(1);
	f.push_back(CHANNEL);
	if (control == BEACON)
	{
		static const uint8_t tim[] = {5, 4, 0, 1, 0, 0};    // nothing is kept back for sleepers
		put(f, tim, sizeof tim);
	}
	queue.push_back(f);
}

void NdsAccessPoint::beacon()
{
	static const uint8_t all[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
	announce(BEACON, all);
}

void NdsAccessPoint::refuse(int control, const uint8_t *to, int reason)
{
	Frame f = begin(control, to, AP);
	put16(f, reason);
	queue.push_back(f);
}

void NdsAccessPoint::management(int subtype, const uint8_t *frame, int len)
{
	const uint8_t *sender = frame + 10, *body = frame + 24, *end = frame + len;
	bool known = state != STRANGER && !memcmp(sender, ds, 6);

	if (subtype == PROBE)
	{
		const uint8_t *name = element(body, end, 0);
		if (!name || !name[1] || our_name(name)) announce(PROBE_OK, sender);
		return;
	}
	if (memcmp(frame + 4, AP, 6)) return;

	if (subtype == AUTH && len >= 30 && get16(body + 2) == 1)
	{
		bool open = get16(body) == 0;
		if (open)
		{
			memcpy(ds, sender, 6);
			state = KNOWN;
		}
		Frame f = begin(AUTH, sender, AP);
		put16(f, get16(body));
		put16(f, 2);
		put16(f, open ? 0 : 13);        // 13: this kind of authentication isn't supported
		queue.push_back(f);
	}
	else if (subtype == ASSOC || subtype == REASSOC)
	{
		int fixed = subtype == ASSOC ? 4 : 10;
		if (len < 24 + fixed) return;
		if (!known) return refuse(DEAUTH, sender, 6);    // not authenticated
		bool ok = our_name(element(body + fixed, end, 0));
		state = ok ? JOINED : KNOWN;
		Frame f = begin(subtype == ASSOC ? ASSOC_OK : REASSOC_OK, sender, AP);
		put16(f, 0x0001);
		put16(f, ok ? 0 : 1);
		put16(f, 0xC001);
		rates(f);
		queue.push_back(f);
	}
	else if (subtype == DISASSOC && known) state = KNOWN;
	else if (subtype == DEAUTH && known) state = STRANGER;
}

void NdsAccessPoint::from_ds(const uint8_t *frame, int len)
{
	if (len < 24 || frame[0] & 3 || frame[1] & 0x40 || queue.size() >= QUEUE) return;
	int type = frame[0] & 0x0C;
	if (type == 0) management(frame[0] & 0xF0, frame, len);
	if (type != 0x08 || (frame[1] & 3) != 1 || memcmp(frame + 4, AP, 6)) return;

	const uint8_t *sender = frame + 10;
	if (state != JOINED || memcmp(sender, ds, 6))
	{
		bool known = state == KNOWN && !memcmp(sender, ds, 6);
		refuse(known ? DISASSOC : DEAUTH, sender, 7);    // not associated
		return;
	}
	if (frame[0] & 0x40 || len < 32 || memcmp(frame + 24, SNAP, 6) || !to_net) return;
	Frame eth;
	put(eth, frame + 16, 6);
	put(eth, sender, 6);
	put(eth, frame + 30, len - 30);
	to_net(&eth[0], eth.size());
}

void NdsAccessPoint::from_net(const uint8_t *eth, int len)
{
	if (state != JOINED || len < 14 || len > 1514 || queue.size() >= QUEUE) return;
	if (!(eth[0] & 1) && memcmp(eth, ds, 6)) return;
	if (!memcmp(eth + 6, ds, 6)) return;
	Frame f = begin(0x0208, eth, eth + 6);
	put(f, SNAP, 6);
	put(f, eth + 12, len - 12);
	queue.push_back(f);
}

// Words of the mailbox
static const int OURS = 2, FROM_DS = 0x4000 / 4, TO_DS = 0x8000 / 4, SLOT = 0x800 / 4;

void NdsWifiMailbox::poll(uint64_t us)
{
	uint32_t core = mem[0];
	if (core >> 24 != 'N') return;
	int num = core >> 16 & 255;
	if (num != number)
	{
		// the core has started, or this program has
		ap.reset();
		number = num;
		read = core;
		written = core >> 8;
		next_beacon = us;
	}
	ap.us = us;

	__sync_synchronize();
	while ((uint8_t)core != read && ((core - read) & 15) <= 8)
	{
		volatile uint32_t *slot = mem + FROM_DS + (read & 7) * SLOT;
		uint32_t f[SLOT];
		int len = (int)(slot[0] >> 16) - 4;
		read = (read + 1) & 15;
		if (len <= 0 || len > 0x800 - 4) continue;
		for (int i = 0; i < (len + 3) / 4; i++) f[i] = slot[1 + i];
		ap.from_ds((uint8_t *)f, len);
	}

	int waiting = (written - (core >> 8)) & 31;
	// A beacon that nobody takes is of no use. The core sets its clock from the time in it, 16 bits at a time,
	// so they must not be about to carry
	if (us >= next_beacon && !waiting && ap.idle() && (us & 0xFFFF) < 0xFF00)
	{
		ap.beacon();
		next_beacon = (us / (INTERVAL * 1024) + 1) * (INTERVAL * 1024);
	}
	NdsAccessPoint::Frame frame;
	while (waiting < 16 && ap.to_ds(frame))
	{
		if (frame.size() > 0x800 - 4) continue;
		uint32_t f[SLOT] = {};
		memcpy(f, &frame[0], frame.size());
		volatile uint32_t *slot = mem + TO_DS + (written & 15) * SLOT;
		slot[0] = (uint32_t)frame.size() << 16 | 0x14;    // at 2 Mbit/s
		for (unsigned i = 0; i < (frame.size() + 3) / 4; i++) slot[1 + i] = f[i];
		written = (written + 1) & 31;
		waiting++;
	}
	__sync_synchronize();
	mem[OURS] = (uint32_t)'W' << 24 | number << 16 | written << 8 | read;
}
