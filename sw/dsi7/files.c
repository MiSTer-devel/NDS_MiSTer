// The DSi's file service (message 20). A message holds the address / 32 of a request in main RAM, and goes back
// when it is done:
//
//   +00  command
//   +04  result
//   +08  bit 0: done
//   +10  arguments and answers, by command
//
// A game's save is a small FAT12 volume in the save chip, "dataPub:", as on a DSi, so other DSi tools can open it.
// Some games have a second one behind it, "dataPrv:". Their sizes are in the game's header.
//
// The game's own file, "nand:/<srl>" or by its name "nand:/title/.../00000000.app", is where it reads its data from.
// Nothing else is on "nand:"; a DSi also has the system font there, "nand:/<sharedFont>".
#include <string.h>
#include "dsi7.h"
#include "fatfs/ff.h"
#include "fatfs/diskio.h"

enum { OK = 0, FAILED = 1, NO_MORE = 3, UNSUPPORTED = 4, BAD_ARGUMENT = 5, NO_ROOM = 6, ALREADY = 7, DENIED = 8, NOT_FOUND = 10, BAD_FORMAT = 14 };

#define FILES 8
static FATFS volume[2];
static FIL   file[FILES];
static DIR   dir[FILES];
static u8    file_used[FILES], dir_used[FILES];
static u32   sectors[2];       // of each volume
static TCHAR path[2][FF_MAX_LFN + 4];

#define GAMES 4               // the game's file can be open several times; these handles come after the others
static u32 game_at[GAMES];    // the place in it, plus 1; 0: not open
#define GAME_SIZE (*(const u32 *)(HEADER + 0x210) ? *(const u32 *)(HEADER + 0x210) : *(const u32 *)(HEADER + 0x80))

// ---- the volumes
static u8 *sector(BYTE v, LBA_t n) { return SAVE + 512 * ((v ? sectors[0] : 0) + n); }

DSTATUS disk_status(BYTE v) { return v < 2 && sectors[v] ? 0 : STA_NODISK; }
DSTATUS disk_initialize(BYTE v) { return disk_status(v); }

DRESULT disk_read(BYTE v, BYTE *p, LBA_t n, UINT count)
{
	if (n + count > sectors[v]) return RES_PARERR;
	memcpy(p, sector(v, n), 512 * count);
	return RES_OK;
}

DRESULT disk_write(BYTE v, const BYTE *p, LBA_t n, UINT count)
{
	if (n + count > sectors[v]) return RES_PARERR;
	memcpy(sector(v, n), p, 512 * count);
	return RES_OK;
}

DRESULT disk_ioctl(BYTE v, BYTE cmd, void *p)
{
	if (cmd == GET_SECTOR_COUNT) *(LBA_t *)p = sectors[v];
	return RES_OK;
}

static void put16(u8 *p, u32 v) { p[0] = v; p[1] = v >> 8; }

// An empty volume as a DSi makes it: the largest count of tracks x heads x heads sectors that fits
static void format(BYTE v)
{
	u8 boot[512];
	u32 max = sectors[v], tracks = 1, heads = 1, size = 1;
	for (;;) {
		if (tracks * (heads + 1) * (heads + 1) > max) break;
		size = tracks * (heads + 1) * (heads + 1); heads++;
		if ((tracks + 1) * heads * heads > max) break;
		size = (tracks + 1) * heads * heads; tracks++;
	}
	u32 cluster = size > 8192 ? 8 : size > 1024 ? 4 : 1, roots = max * 512 < 0x8C000 ? 32 : 512;
	u32 fat = ((size + cluster - 1) / cluster + 1) / 2 * 3, fats = (fat + 511) / 512;
	memset(boot, 0, 512);
	boot[0] = 0xE9;
	memcpy(boot + 3, "MSWIN4.1", 8);
	put16(boot + 11, 512); boot[13] = cluster; put16(boot + 14, 1); boot[16] = 2; put16(boot + 17, roots);
	put16(boot + 19, size); boot[21] = 0xF8; put16(boot + 22, fats); put16(boot + 24, tracks); put16(boot + 26, heads);
	boot[36] = 5; boot[38] = 0x29; put16(boot + 39, 0x5678); put16(boot + 41, 0x1234);
	memcpy(boot + 43, "VOLUMELABELFAT12   ", 19);
	put16(boot + 510, 0xAA55);
	for (u32 n = 0; n < 1 + 2 * fats + roots / 16; n++) memset(sector(v, n), 0, 512);
	for (u32 k = 0; k < 2; k++) { u8 *f = sector(v, 1 + k * fats); f[0] = 0xF8; f[1] = f[2] = 0xFF; }
	disk_write(v, boot, 0, 1);
}

static char *hex(char *o, u32 v)
{
	for (int s = 28; s >= 0; s -= 4) *o++ = "0123456789abcdef"[v >> s & 15];
	return o;
}

void files_start(void)
{
	char *o = GAME_PATH;
	memcpy(o, "nand:/title/", 12); o = hex(o + 12, *(const u32 *)(HEADER + 0x234));
	*o++ = '/'; o = hex(o, *(const u32 *)(HEADER + 0x230));
	memcpy(o, "/content/00000000.app", 22);

	static const TCHAR *const name[2] = {(const TCHAR *)L"0:", (const TCHAR *)L"1:"};
	for (int v = 0; v < 2; v++) {
		sectors[v] = *(const u32 *)(HEADER + 0x238 + 4 * v) / 512;
		if ((v ? sectors[0] : 0) + sectors[v] > 2048) sectors[v] = 0;  // more than the save chip holds
		if (!sectors[v]) continue;
		u8 *b = sector(v, 0);
		if (b[510] != 0x55 || b[511] != 0xAA) format(v);
		f_mount(&volume[v], name[v], 0);
	}
}

// ---- arguments
static u32 done(FRESULT r)
{
	switch (r) {
	case FR_OK: return OK;
	case FR_NO_FILE: case FR_NO_PATH: return NOT_FOUND;
	case FR_EXIST: return ALREADY;
	case FR_DENIED: case FR_WRITE_PROTECTED: return DENIED;
	case FR_INVALID_NAME: case FR_INVALID_OBJECT: case FR_INVALID_PARAMETER: return BAD_ARGUMENT;
	case FR_NOT_ENABLED: case FR_INVALID_DRIVE: return NOT_FOUND;
	case FR_NO_FILESYSTEM: return BAD_FORMAT;
	case FR_TOO_MANY_OPEN_FILES: return NO_ROOM;
	default: return FAILED;
	}
}

// "dataPub:/name" to "0:/name"; other storage doesn't exist here
static const TCHAR *path_of(const u8 *arg, int k)
{
	static const char name[2][9] = {"dataPub:", "dataPrv:"};
	const u16 *p = (const u16 *)arg;
	for (int v = 0; v < 2; v++) {
		int i = 0;
		while (name[v][i] && p[i] == (u8)name[v][i]) i++;
		if (name[v][i] || !sectors[v]) continue;
		TCHAR *o = path[k];
		*o++ = '0' + v; *o++ = ':'; *o++ = '/';
		if (p[i] == '/') i++;
		for (int n = 0; p[i] && n < FF_MAX_LFN; n++) *o++ = p[i++];
		*o = 0;
		return path[k];
	}
	return 0;
}

static int same(const u16 *p, const char *n)
{
	while (*n && *p == (u8)*n) n++, p++;
	return !*n && !*p;
}

static int is_game(const u16 *p) { return same(p, "nand:/<srl>") || same(p, GAME_PATH); }

static int volume_of(const u8 *arg)  // a drive's name in ASCII
{
	return !memcmp(arg, "dataPub", 7) && sectors[0] ? 0 : !memcmp(arg, "dataPrv", 7) && sectors[1] ? 1 : -1;
}

static FIL *file_of(u32 handle) { return handle - 1 < FILES && file_used[handle - 1] ? &file[handle - 1] : 0; }

static int unused(const u8 *t) { for (int i = 0; i < FILES; i++) if (!t[i]) return i; return -1; }

#define W(o) (*(u32 *)(r + (o)))

// ---- the commands
// Those for the game's file; -1: not for it
static int game_command(u8 *r)
{
	u32 c = W(0), *at = 0;
	if (c == 14 && is_game((u16 *)(r + 0x24))) {
		if (r[0x14] != 'r' || r[0x15] == '+') return DENIED;
		for (int i = 0; i < GAMES; i++) if (!game_at[i]) { game_at[i] = 1; W(0x10) = FILES + 1 + i; return OK; }
		return NO_ROOM;
	}
	if (c == 6 && is_game((u16 *)(r + 0x10))) {
		W(0x45C) = GAME_SIZE; W(0x460) = W(0x464) = W(0x468) = 0x28210000; W(0x46C) = AM_RDO;
		return OK;
	}
	if ((c < 15 || c > 21) && c != 29) return -1;
	if (W(0x10) - FILES - 1 >= GAMES) return -1;
	at = &game_at[W(0x10) - FILES - 1];
	if (!*at) return BAD_ARGUMENT;
	u32 here = *at - 1;
	switch (c) {
	case 15: *at = 0; W(0x10) = 0; return OK;
	case 16: {
		u32 n = W(0x18), left = GAME_SIZE - here;
		if (n > left) n = left;
		memcpy((void *)W(0x14), GAME + here, n);
		*at += n; W(0x18) = n;
		return OK;
	}
	case 18: {
		u32 to = W(0x14) + (W(0x18) == 1 ? here : W(0x18) == 2 ? GAME_SIZE : 0);
		if (to > GAME_SIZE) return BAD_ARGUMENT;
		*at = to + 1; W(0x14) = to;
		return OK;
	}
	case 20: W(0x14) = GAME_SIZE; return OK;
	case 19: case 29: return OK;
	}
	return DENIED;
}

static u32 command(u8 *r)
{
	const TCHAR *p = 0;
	FIL *f = 0;
	FRESULT e;
	UINT n;
	int i = game_command(r);
	u32 c = W(0);
	if (i >= 0) return i;

	switch (c) {  // those with a path
	case 6: case 7: case 9: case 10: case 12: case 13: p = path_of(r + 0x10, 0); break;
	case 11: p = path_of(r + 0x20, 0); break;
	case 8: case 14: case 22: p = path_of(r + 0x24, 0); break;
	case 15: case 16: case 17: case 18: case 19: case 20: case 21: case 29:
		f = file_of(W(0x10));
		if (!f) { if (c == 16 || c == 17) W(0x18) = ~0u; return BAD_ARGUMENT; }
		p = path[0];
		break;
	default: p = path[0];
	}
	if (!p) return NOT_FOUND;

	switch (c) {
	case 0: case 1: case 3: case 5: case 25: case 26:  // mount, unmount, check, write everything out; mount and unmount all
		return OK;
	case 2:  // format
		if ((i = volume_of(r + 0x10)) < 0) return NOT_FOUND;
		format(i);
		f_mount(&volume[i], i ? (const TCHAR *)L"1:" : (const TCHAR *)L"0:", 0);
		return OK;
	case 4: {  // room on a drive
		FATFS *v;
		DWORD room;
		if ((i = volume_of(r + 0x10)) < 0) return NOT_FOUND;
		if ((e = f_getfree(i ? (const TCHAR *)L"1:" : (const TCHAR *)L"0:", &room, &v))) return done(e);
		u32 size = 512 * v->csize, all = v->n_fatent - 2;
		W(0x20) = size * all; W(0x24) = 0; W(0x28) = size * room; W(0x2C) = 0;
		W(0x30) = FILES; W(0x34) = 0; W(0x38) = FILES; W(0x3C) = 0;
		for (int k = 0; k < FILES; k++) { W(0x34) += !file_used[k]; W(0x3C) += !dir_used[k]; }
		W(0x40) = 512; W(0x44) = v->csize; W(0x48) = all; W(0x4C) = room; W(0x50) = 0;
		return OK;
	}
	case 6: {  // facts about a path
		FILINFO q;
		if (!p[3]) memset(&q, 0, sizeof q), q.fattrib = AM_DIR;
		else if ((e = f_stat(p, &q))) return done(e);
		W(0x45C) = q.fsize;
		W(0x460) = W(0x464) = W(0x468) = (u32)q.fdate << 16 | q.ftime;
		W(0x46C) = q.fattrib;
		return OK;
	}
	case 7: {
		FILINFO q;
		return done(f_stat(p, &q) ? FR_NO_FILE : f_chmod(p, W(0x46C), AM_RDO | AM_HID | AM_SYS | AM_ARC));
	}
	case 8: {  // create; +10: over an old one
		FIL t;
		e = f_open(&t, p, FA_WRITE | (W(0x10) ? FA_CREATE_ALWAYS : FA_CREATE_NEW));
		if (e == FR_DENIED) return NO_ROOM;
		return done(e ? e : f_close(&t));
	}
	case 9: case 12:  // delete a file, a folder
		e = f_unlink(p);
		return e == FR_NO_FILE || e == FR_NO_PATH ? ALREADY : done(e);
	case 10: case 13: {  // rename
		const TCHAR *to = path_of(r + 0x23C, 1);
		return to ? done(f_rename(p, to)) : NOT_FOUND;
	}
	case 11:
		e = f_mkdir(p);
		return e == FR_DENIED ? NO_ROOM : done(e);
	case 14: {  // open; +14: "r", "r+", "w" or "w+". A file must be there also for "w", which empties it
		int w = r[0x14] == 'w', plus = r[0x15] == '+';
		if ((i = unused(file_used)) < 0) return NO_ROOM;
		e = f_open(&file[i], p, (w && !plus ? FA_WRITE : plus ? FA_READ | FA_WRITE : FA_READ) | FA_OPEN_EXISTING);
		if (!e && w && (e = f_truncate(&file[i]))) f_close(&file[i]);
		if (e) return done(e);
		file_used[i] = 1;
		W(0x10) = i + 1;
		return OK;
	}
	case 15:
		file_used[f - file] = 0;
		W(0x10) = 0;
		return done(f_close(f));
	case 16:
		e = f_read(f, (void *)W(0x14), W(0x18), &n);
		W(0x18) = e ? ~0u : n;
		return done(e);
	case 17: {
		u32 want = W(0x18);
		e = f_write(f, (void *)W(0x14), want, &n);
		W(0x18) = e ? ~0u : n;
		return e ? done(e) : n < want ? NO_ROOM : OK;
	}
	case 18: {  // seek; +18: from the start, from here, from the end
		u32 to = W(0x14) + (W(0x18) == 1 ? f_tell(f) : W(0x18) == 2 ? f_size(f) : 0);
		if (to > f_size(f)) return BAD_ARGUMENT;
		if ((e = f_lseek(f, to))) return done(e);
		W(0x14) = to;
		return OK;
	}
	case 19:
		return done(f_sync(f));
	case 20:
		W(0x14) = f_size(f);
		return OK;
	case 21: {  // set the length
		u32 at = f_tell(f), to = W(0x14);
		if ((e = f_lseek(f, to))) return done(e);
		if (f_tell(f) != to) return NO_ROOM;
		if ((e = f_truncate(f))) return done(e);
		return done(f_lseek(f, at < to ? at : to));
	}
	case 22:  // open a folder
		if ((i = unused(dir_used)) < 0) return NO_ROOM;
		if ((e = f_opendir(&dir[i], p))) return done(e);
		dir_used[i] = 1;
		W(0x10) = i + 1;
		return OK;
	case 23: case 24: {
		FILINFO q;
		i = W(0x10) - 1;
		if ((u32)i >= FILES || !dir_used[i]) return BAD_ARGUMENT;
		if (c == 23) { dir_used[i] = 0; W(0x10) = 0; return done(f_closedir(&dir[i])); }
		if ((e = f_readdir(&dir[i], &q))) return done(e);
		if (!q.fname[0]) return NO_MORE;
		for (n = 0; n < 13; n++) if (!(r[0x14 + n] = q.altname[0] ? q.altname[n] : q.fname[n])) break;
		for (n = 0; (((u16 *)(r + 0x24))[n] = q.fname[n]); n++) ;
		W(0x230) = q.fsize;
		W(0x238) = (u32)q.fdate << 16 | q.ftime;
		W(0x240) = q.fattrib;
		return OK;
	}
	case 29:
		return OK;  // a buffer for faster seeks
	}
	return UNSUPPORTED;
}

void files_message(u32 data)
{
	u8 *r = (u8 *)(data << 5);
	if (W(0) == 0x80000000) {  // the first one asks for the names of all storage, one after the other
		char *o = (char *)W(0x18);
		static const char name[2][8] = {"dataPub", "dataPrv"};
		if (o) {
			memcpy(o, "nand", 5); o += 5;
			for (int v = 0; v < 2; v++) if (sectors[v]) { memcpy(o, name[v], 8); o += 8; }
			*o = 0;
		}
		W(4) = OK;
	} else W(4) = command(r);
	W(8) |= 1;
	send(20, data);
}
