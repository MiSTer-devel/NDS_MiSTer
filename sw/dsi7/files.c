// The DSi's file service (message 20). A message holds the address / 32 of a request in main RAM, and goes back
// when it is done:
//
//   +00  command
//   +04  result
//   +08  bit 0: done
//   +10  arguments and answers, by command
//
// A game's save is a small FAT12 volume in the save chip, "dataPub:", as on a DSi, so other DSi tools can open it.
// Some games have a second one behind it, "dataPrv:". Their sizes are in the game's header. A game can have its own save
// under a second name as well, "otherPub:" and "otherPrv:".
//
// "photo:" is the camera's album, which some games open at their start and can't do without. Ours is an empty one in
// RAM: what a game puts there is gone with the next start. "share:" is storage that titles have in common, for sounds
// and the like. Here each has its own, behind its save if that is a large one, else in RAM too.
//
// The game's own file, "nand:/<srl>" or by its name "nand:/title/.../00000000.app", is where it reads its data from.
// "nand:/<sharedFont>" is the DSi's system font, a file of ours in the same format. Nothing else is on "nand:".
// The core shows the ARM7 the game's file, the save and the font in the GBA slot's area and behind it.
#include <string.h>
#include "system.h"
#include "fatfs/ff.h"
#include "fatfs/diskio.h"

enum { OK = 0, FAILED = 1, NO_MORE = 3, UNSUPPORTED = 4, BAD_ARGUMENT = 5, NO_ROOM = 6, ALREADY = 7, DENIED = 8, NOT_FOUND = 10, BAD_FORMAT = 14 };

#define HEADER ((const u8 *)0x02FFE000)  // the game's
#define GAME   ((const u8 *)0x08000000)  // its file
#define SAVE   ((u8 *)0x0D000000)        // the save chip's memory, 1 MiB
#define LARGE  ((u8 *)0x0C000000)        // the same for a game that wants more, up to 16 MiB
#define FONT   ((const u8 *)0x0D100000)  // the system font's file, up to 1 MiB
#define GAME_PATH ((char *)0x02FFDFC0)   // where a DSi's launcher leaves the name of the game's file

#define EXMEMSTAT REG16(0x04000204)

#define FILES 8
#define VOLUMES 4
#define ALBUM   2  // the photo album's volume
#define SHARE   3
static MAIN_RAM FATFS volume[VOLUMES];
static MAIN_RAM FIL   file[FILES];  // open files. Several handles may have the same one: they share its length and data
static struct { FIL *f; u32 here, rights; } handle[FILES];  // and have their own place and rights. f 0: free
static MAIN_RAM TCHAR file_path[FILES][FF_MAX_LFN + 4];
static MAIN_RAM DIR   dir[FILES];
static MAIN_RAM FIL   other;   // for a moment, inside one command
static u8    dir_used[FILES];
static u8   *base[VOLUMES];  // where each volume lies. The save is in SAVE or LARGE, by the sizes in the header, as the core decides it
static u32   sectors[VOLUMES];  // 0: there is none
static const TCHAR *const drive[VOLUMES] = {(const TCHAR *)L"0:", (const TCHAR *)L"1:", (const TCHAR *)L"2:", (const TCHAR *)L"3:"};
static MAIN_RAM u8 album[256][512], share[256][512];
static MAIN_RAM TCHAR path[2][FF_MAX_LFN + 4];

#define DRIVES 6
static const char drive_name[DRIVES][9] = {"dataPub", "dataPrv", "otherPub", "otherPrv", "photo", "share"};
static const u8 volume_of[DRIVES] = {0, 1, 0, 1, ALBUM, SHARE};
#define SECOND 4
static u8 second[SECOND];  // the drives a game has asked for: 2, 3 or 5, by handle; 0: free

// A read from the game's file goes on in parts, so that others get their turn in between
#define PART 0x8000
static struct { u8 *to; const u8 *from; u32 left; } copy;

#define FIXED 4  // handles for the game's file and the font come after the others; a file can be open several times
static struct { const u8 *at; u32 size, here; } fixed[FIXED];  // at 0: free
#define GAME_SIZE (*(const u32 *)(HEADER + 0x210) ? *(const u32 *)(HEADER + 0x210) : *(const u32 *)(HEADER + 0x80))

// ---- the volumes
static u8 *sector(BYTE v, LBA_t n) { return base[v] + 512 * n; }
static int inside(BYTE v, LBA_t n, UINT count) { return n < sectors[v] && count <= sectors[v] - n; }

DSTATUS disk_status(BYTE v) { return v < VOLUMES && sectors[v] ? 0 : STA_NODISK; }
DSTATUS disk_initialize(BYTE v) { return disk_status(v); }

DRESULT disk_read(BYTE v, BYTE *p, LBA_t n, UINT count)
{
	if (!inside(v, n, count)) return RES_PARERR;
	memcpy(p, sector(v, n), 512 * count);
	return RES_OK;
}

DRESULT disk_write(BYTE v, const BYTE *p, LBA_t n, UINT count)
{
	if (!inside(v, n, count)) return RES_PARERR;
	memcpy(sector(v, n), p, 512 * count);
	return RES_OK;
}

DRESULT disk_ioctl(BYTE v, BYTE cmd, void *p)
{
	if (cmd == GET_SECTOR_COUNT) *(LBA_t *)p = sectors[v];
	return RES_OK;
}

static void put16(u8 *p, u32 v) { p[0] = v; p[1] = v >> 8; }

// An empty volume as a DSi makes it: the largest count of tracks x heads x heads sectors that fits. 0: too small for one
static int format(BYTE v)
{
	u8 boot[512];
	u32 max = sectors[v], tracks = 1, heads = 1, size = 1;
	for (;;) {
		if (tracks * (heads + 1) * (heads + 1) > max) break;
		size = tracks * (heads + 1) * (heads + 1); heads++;
		if ((tracks + 1) * heads * heads > max) break;
		size = (tracks + 1) * heads * heads; tracks++;
	}
	// and one track more, if only the heads didn't fit: Flipnote Studio takes no volume of less than 97% of its size
	if ((tracks + 1) * heads * heads <= max) size = ++tracks * heads * heads;
	u32 cluster = size > 8192 ? 8 : size > 1024 ? 4 : 1, roots = max * 512 < 0x8C000 ? 32 : 512;
	u32 fat = ((size + cluster - 1) / cluster + 1) / 2 * 3, fats = (fat + 511) / 512;
	if (1 + 2 * fats + roots / 16 >= size) return 0;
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

	// nothing on it is open any more
	for (int i = 0; i < FILES; i++) {
		if (handle[i].f && handle[i].f->obj.fs == &volume[v]) handle[i].f = 0;
		if (dir[i].obj.fs == &volume[v]) dir_used[i] = 0;
	}
	f_mount(&volume[v], drive[v], 0);
	return 1;
}

// The album's folders, and the list of its pictures with nothing in it: a header, then room for 500 entries
static void fill_album(void)
{
	static const TCHAR *const folder[] = {(const TCHAR *)L"2:/DCIM", (const TCHAR *)L"2:/private", (const TCHAR *)L"2:/private/ds",
		(const TCHAR *)L"2:/private/ds/app", (const TCHAR *)L"2:/private/ds/app/484E494A", (const TCHAR *)L"2:/private/ds/app/484E494A/DCIM"};
	u8 list[32] = {'0', 'T', 'I', 'P', '0', '0', '_', '1'};
	UINT n;
	for (u32 i = 0; i < sizeof folder / sizeof *folder; i++) f_mkdir(folder[i]);
	put16(list + 8, 500); list[11] = 1; put16(list + 22, 24);
	u32 crc = 0;
	for (u32 i = 0; i < 24 + 500 * 16 + 8; i++) {
		if (i < 24) crc ^= list[i];
		for (int b = 0; b < 8; b++) crc = crc & 1 ? crc >> 1 ^ 0xA001 : crc >> 1;
	}
	put16(list + 20, crc);
	if (f_open(&other, (const TCHAR *)L"2:/private/ds/app/484E494A/pit.bin", FA_WRITE | FA_CREATE_NEW)) return;
	for (u32 at = 0; at < 24 + 500 * 16 + 8; at += 32) {
		f_write(&other, list, 32, &n);
		memset(list, 0, 32);
	}
	f_close(&other);
}

static int blank(const u32 *p)  // a sector nobody has written
{
	for (int i = 1; i < 128; i++) if (p[i] != p[0]) return 0;
	return !p[0] || !~p[0];
}

static char *hex(char *o, u32 v)
{
	for (int s = 28; s >= 0; s -= 4) *o++ = "0123456789abcdef"[v >> s & 15];
	return o;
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

static int exists(int d)  // a drive, by its place in drive_name[]
{
	int there = d < 2 || d == 4;
	for (int i = 0; i < SECOND; i++) there |= second[i] == d;
	return there && sectors[volume_of[d]];
}

// "dataPub:/name" to "0:/name"; other storage doesn't exist here
static const TCHAR *path_of(const u8 *arg, int k)
{
	const u16 *p = (const u16 *)arg;
	for (int d = 0; d < DRIVES; d++) {
		int i = 0;
		while (drive_name[d][i] && p[i] == (u8)drive_name[d][i]) i++;
		if (drive_name[d][i] || p[i++] != ':' || !exists(d)) continue;
		TCHAR *o = path[k];
		*o++ = '0' + volume_of[d]; *o++ = ':'; *o++ = '/';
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

// The font's length: its table of contents has the last part's size and place. 0: the core has none
static u32 font_size(void)
{
	u32 n = FONT[0x84];
	if (FONT[0] || FONT[1] != 1 || !n || n > 9) return 0;
	const u32 *last = (const u32 *)(FONT + 0xA0 + 0x40 * (n - 1) + 0x20);
	if (last[0] > 0x100000 || last[1] > 0x100000 - last[0]) return 0;
	return (last[0] + last[1] + 15) & ~15u;
}

static u32 fixed_file(const u16 *p, const u8 **at)  // its size; 0: no such file
{
	if (same(p, "nand:/<srl>") || same(p, GAME_PATH)) { *at = GAME; return GAME_SIZE; }
	*at = FONT;
	return same(p, "nand:/<sharedFont>") ? font_size() : 0;
}

static int name_of(const u8 *arg)  // a drive's name in ASCII, with a colon or without
{
	for (int d = 0; d < DRIVES; d++) {
		int n = 0;
		while (drive_name[d][n] && arg[n] == (u8)drive_name[d][n]) n++;
		if (!drive_name[d][n] && !arg[n + (arg[n] == ':')]) return d;
	}
	return -1;
}

static int drive_of(const u8 *arg) { int d = name_of(arg); return d >= 0 && exists(d) ? d : -1; }

// The open file that is the same as f, by its directory entry; 0: none
static FIL *already_open(const FIL *f)
{
	for (int i = 0; i < FILES; i++) {
		FIL *g = handle[i].f;
		if (g && g->obj.fs == f->obj.fs && g->dir_sect == f->dir_sect && g->dir_ptr == f->dir_ptr) return g;
	}
	return 0;
}

static FIL *path_is_open(const TCHAR *p) { return f_open(&other, p, FA_READ) ? 0 : already_open(&other); }

static int handles(const FIL *f, u32 rights)  // how many have f, with any of these rights
{
	int n = 0;
	for (int i = 0; i < FILES; i++) n += handle[i].f == f && handle[i].rights & rights;
	return n;
}

static FRESULT empty(FIL *f)
{
	FRESULT e = f_lseek(f, 0);
	f->flag |= FA_WRITE;
	return e ? e : f_truncate(f);
}

static u32 write_out(void)  // all open files, also after an error; the first one counts
{
	u32 e = OK;
	for (int i = 0; i < VOLUMES; i++) {  // the sector FatFs holds: after a command that failed it may still wait, in both FATs
		FATFS *v = &volume[i];
		if (!v->fs_type || !v->wflag) continue;
		if (disk_write(i, v->win, v->winsect, 1)) { e = FAILED; continue; }
		v->wflag = 0;
		if (v->n_fats == 2 && v->winsect - v->fatbase < v->fsize) disk_write(i, v->win, v->winsect + v->fsize, 1);
	}
	for (int i = 0; i < FILES; i++) if (handle[i].f && handle[i].f->obj.fs) {
		u32 this = done(f_sync(handle[i].f));
		if (!e) e = this;
	}
	return e;
}

// Forget all we know of the volumes, at the start and after a save state was loaded: what we have of the FAT and of the
// open files is old then, and writing by it would damage the save. The files are opened anew by their names. One that
// is gone (its obj.fs is 0) can only be closed, also when there is a new one of its name. An open folder has ended
static void look_anew(void)
{
	u32 open = 0;
	STATE_LOADED = 0;
	for (int v = 0; v < VOLUMES; v++) if (sectors[v]) f_mount(&volume[v], drive[v], 0);
	for (int i = 0; i < FILES; i++) {
		if (file[i].obj.fs && handles(&file[i], ~0u)) open |= 1u << i;
		file[i].obj.fs = dir[i].obj.fs = 0;
	}
	// command() sets the handles' rights. A long and a short name may mean one file now: only the first gets it
	for (int i = 0; i < FILES; i++) if (open >> i & 1 && !path_is_open(file_path[i])) f_open(&file[i], file_path[i], FA_READ);
	// a new save only. If it is damaged the game learns that, and may format it
	for (int v = 0; v < VOLUMES; v++) if (v != ALBUM) if (sectors[v] && blank((const u32 *)sector(v, 0))) format(v);
}

// Memory a request may name: only main RAM. Else a wrong address could reach the save, or our own work RAM
static int in_ram(u32 at, u32 n) { return !n || (at >= 0x02000000 && n <= 0x01000000 && at <= 0x03000000 - n); }

#define W(o) (*(u32 *)(r + (o)))

// ---- the commands
// Those for the game's file and the font; -1: not for them
static int fixed_command(u8 *r)
{
	u32 c = W(0), size;
	const u8 *at;
	if (c == 14 && (size = fixed_file((u16 *)(r + 0x24), &at))) {
		if (r[0x14] != 'r' || r[0x15] == '+') return DENIED;
		for (int i = 0; i < FIXED; i++) if (!fixed[i].at) {
			fixed[i].at = at; fixed[i].size = size; fixed[i].here = 0;
			W(0x10) = FILES + 1 + i;
			return OK;
		}
		return NO_ROOM;
	}
	if (c == 6 && (size = fixed_file((u16 *)(r + 0x10), &at))) {
		W(0x45C) = size; W(0x460) = W(0x464) = W(0x468) = 0x28210000; W(0x46C) = AM_RDO;
		return OK;
	}
	if ((c < 15 || c > 21) && c != 29) return -1;
	u32 i = W(0x10) - FILES - 1;
	if (i >= FIXED) return -1;
	if (!fixed[i].at) return BAD_ARGUMENT;
	u32 here = fixed[i].here;
	size = fixed[i].size;
	switch (c) {
	case 15: fixed[i].at = 0; W(0x10) = 0; return OK;
	case 16: {
		u32 n = W(0x18), left = size - here;
		if (n > left) n = left;
		if (!in_ram(W(0x14), n)) { W(0x18) = ~0u; return BAD_ARGUMENT; }
		copy.to = (u8 *)W(0x14); copy.from = fixed[i].at + here; copy.left = n;
		fixed[i].here += n; W(0x18) = n;
		return OK;
	}
	case 18: {
		u32 to = W(0x14) + (W(0x18) == 1 ? here : W(0x18) == 2 ? size : 0);
		if (to > size) return BAD_ARGUMENT;
		fixed[i].here = W(0x14) = to;
		return OK;
	}
	case 20: W(0x14) = size; return OK;
	case 19: case 29: return OK;
	}
	return DENIED;
}

static u32 command(u8 *r)
{
	const TCHAR *p;
	FIL *f = 0;
	FRESULT e;
	UINT n;
	int i = fixed_command(r);
	u32 c = W(0), h = W(0x10) - 1;
	if (i >= 0) return i;

	switch (c) {  // those with a path
	case 6: case 7: case 9: case 10: case 12: case 13: p = path_of(r + 0x10, 0); break;
	case 11: p = path_of(r + 0x20, 0); break;
	case 8: case 14: case 22: p = path_of(r + 0x24, 0); break;
	case 15: case 16: case 17: case 18: case 19: case 20: case 21: case 29:
		if (h < FILES) f = handle[h].f;
		if (!f || (!f->obj.fs && c != 15)) { if (c == 16 || c == 17) W(0x18) = ~0u; return f ? FAILED : BAD_ARGUMENT; }
		p = path[0];
		if (c != 16 && c != 17 && c != 18 && c != 21) break;
		f->flag = (f->flag & ~(FA_READ | FA_WRITE)) | handle[h].rights;
		if (handle[h].here > f_size(f)) handle[h].here = f_size(f);  // another one has shortened it
		if (f_tell(f) != handle[h].here && (e = f_lseek(f, handle[h].here))) return done(e);
		break;
	default: p = path[0];
	}
	if (!p) return NOT_FOUND;

	switch (c) {
	case 0: case 1: case 3: case 5: case 25: case 26:  // mount, unmount, check, write everything out, mount and unmount all
		return OK;  // work() writes out after each command
	case 2: case 30:  // format, erase
		if ((i = drive_of(r + 0x10)) < 0) return NOT_FOUND;
		if (c == 30 && i > 1) return DENIED;
		if (!format(volume_of[i])) return FAILED;
		if (volume_of[i] == ALBUM) fill_album();
		return OK;
	case 4: {  // room on a drive
		FATFS *v;
		DWORD room;
		if ((i = drive_of(r + 0x10)) < 0) return NOT_FOUND;
		if ((e = f_getfree(drive[volume_of[i]], &room, &v))) return done(e);
		u32 size = 512 * v->csize, all = v->n_fatent - 2;
		W(0x20) = size * all; W(0x24) = 0; W(0x28) = size * room; W(0x2C) = 0;
		W(0x30) = FILES; W(0x34) = 0; W(0x38) = FILES; W(0x3C) = 0;
		for (int k = 0; k < FILES; k++) { W(0x34) += !handle[k].f; W(0x3C) += !dir_used[k]; }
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
	case 8: {  // create. +10 asks for an empty file, but an old one stays: some games do this before each access to a save
		FILINFO q;
		if (!f_stat(p, &q)) return q.fattrib & AM_DIR ? DENIED : ALREADY;
		e = f_open(&other, p, FA_WRITE | FA_CREATE_NEW);
		if (e == FR_DENIED) return NO_ROOM;
		return done(e ? e : f_close(&other));
	}
	// An open file can't be deleted or renamed: the next write would hit something else. It isn't emptied either while
	// a handle may write
	case 9: case 12:  // delete a file, a folder
		if (path_is_open(p)) return DENIED;
		e = f_unlink(p);
		return e == FR_NO_FILE || e == FR_NO_PATH ? ALREADY : done(e);
	case 10: case 13: {  // rename
		const TCHAR *to = path_of(r + 0x23C, 1);
		if (!to) return NOT_FOUND;
		if (*p != *to || path_is_open(p)) return DENIED;  // FatFs would stay on the first volume
		e = f_rename(p, to);
		// files in a renamed folder stay open, but have lost their path: after a save state is loaded they are gone
		for (i = 0; i < FILES; i++) if (path_is_open(file_path[i]) != &file[i]) *file_path[i] = 0;
		return done(e);
	}
	case 11:
		e = f_mkdir(p);
		return e == FR_DENIED ? NO_ROOM : done(e);
	case 14: {  // open; +14: "r", "r+", "w" or "w+". A file must be there also for "w", which empties it
		int w = r[0x14] == 'w', plus = r[0x15] == '+';
		u32 rights = w && !plus ? FA_WRITE : plus ? FA_READ | FA_WRITE : FA_READ;
		for (h = 0; handle[h].f; ) if (++h == FILES) return NO_ROOM;
		for (f = file; handles(f, ~0u); ) f++;
		if ((e = f_open(f, p, rights | FA_OPEN_EXISTING))) return done(e);
		FIL *there = already_open(f);
		if (there) f = there;
		else memcpy(file_path[f - file], p, sizeof *file_path);
		if (w && handles(f, FA_WRITE)) return DENIED;
		if (w && (e = empty(f))) return done(e);
		handle[h].f = f; handle[h].here = 0; handle[h].rights = rights;
		W(0x10) = h + 1;
		return OK;
	}
	case 15:
		if (f->obj.fs && (e = f_sync(f))) return done(e);  // it couldn't be written out: the game may try again
		handle[h].f = 0;
		W(0x10) = 0;
		return OK;
	case 16:
		n = f_size(f) - f_tell(f);
		if (W(0x18) > n) W(0x18) = n;
		if (!in_ram(W(0x14), W(0x18))) { W(0x18) = ~0u; return BAD_ARGUMENT; }
		e = f_read(f, (void *)W(0x14), W(0x18), &n);
		handle[h].here = f_tell(f);
		W(0x18) = e ? ~0u : n;
		return done(e);
	case 17: {
		u32 want = W(0x18);
		if (!in_ram(W(0x14), want)) { W(0x18) = ~0u; return BAD_ARGUMENT; }
		e = f_write(f, (void *)W(0x14), want, &n);
		handle[h].here = f_tell(f);
		W(0x18) = e ? ~0u : n;
		return e ? done(e) : n < want ? NO_ROOM : OK;
	}
	case 18: {  // seek; +18: from the start, from here, from the end
		u32 to = W(0x14) + (W(0x18) == 1 ? f_tell(f) : W(0x18) == 2 ? f_size(f) : 0);
		if (to > f_size(f)) return BAD_ARGUMENT;
		if ((e = f_lseek(f, to))) return done(e);
		W(0x14) = handle[h].here = to;
		return OK;
	}
	case 19:
		return done(f_sync(f));
	case 20:
		W(0x14) = f_size(f);
		return OK;
	case 21: {  // set the length
		u32 at = f_tell(f), to = W(0x14);
		if (to < f_size(f) && handles(f, FA_WRITE) > !!(handle[h].rights & FA_WRITE)) return DENIED;
		if ((e = f_lseek(f, to))) return done(e);
		if (f_tell(f) != to) return NO_ROOM;
		if ((e = f_truncate(f))) return done(e);
		return done(f_lseek(f, at < to ? at : to));
	}
	case 22:  // open a folder. The path ends with what to look for in it; only "*" is known, which is all
		for (i = 0; dir_used[i]; ) if (++i == FILES) return NO_ROOM;
		for (n = 3; path[0][n]; ) n++;
		if (path[0][n - 1] == '*' && path[0][n - 2] == '/') path[0][n - 1] = 0;
		if ((e = f_opendir(&dir[i], p))) return done(e);
		dir_used[i] = 1;
		W(0x10) = i + 1;
		return OK;
	case 23: case 24: {
		FILINFO q;
		i = W(0x10) - 1;
		if ((u32)i >= FILES || !dir_used[i]) return BAD_ARGUMENT;
		if (c == 23) { dir_used[i] = 0; W(0x10) = 0; return OK; }
		if (!dir[i].obj.fs) return NO_MORE;
		if ((e = f_readdir(&dir[i], &q))) return done(e);
		if (!q.fname[0]) return NO_MORE;
		for (n = 0; n < 13; n++) if (!(r[0x14 + n] = q.altname[0] ? q.altname[n] : q.fname[n])) break;
		for (n = 0; (((u16 *)(r + 0x24))[n] = q.fname[n]); n++) ;
		W(0x230) = q.fsize;
		W(0x238) = (u32)q.fdate << 16 | q.ftime;
		W(0x240) = q.fattrib;
		return OK;
	}
	case 27:  // a title's save as another drive. Only the game's own is here
		if (!r[0x1C]) {  // no name: take it down
			if (W(0x18) >= SECOND) return BAD_ARGUMENT;
			if (!second[W(0x18)]) return ALREADY;
			second[W(0x18)] = 0;
			return OK;
		}
		for (n = 0; second[n]; ) if (++n == SECOND) return NO_ROOM;
		i = name_of(r + 0x1C);
		if (i < 2 || i == 4 || !sectors[volume_of[i]] || (i < 4 && memcmp(r + 0x10, HEADER + 0x230, 8))) return DENIED;
		second[n] = i;
		W(0x18) = n;
		return OK;
	case 28: case 29:  // settings for diagnosis, a buffer for faster seeks
		return OK;
	case 32:  // which numbered files are on the SD card; +19: how they begin, +1F: their extension
		return r[0x19] && r[0x1F] ? NOT_FOUND : BAD_ARGUMENT;
	}
	return UNSUPPORTED;
}

// The first request asks for the names of all storage, one after the other
static u32 names(u8 *r)
{
	char *o = (char *)W(0x18);
	if (!o) return OK;
	if (!in_ram(W(0x18), 5 + 2 * 8 + 6 + 1)) return BAD_ARGUMENT;
	memcpy(o, "nand", 5); o += 5;
	for (int v = 0; v < 2; v++) if (sectors[v]) { memcpy(o, drive_name[v], 8); o += 8; }
	memcpy(o, "photo", 6); o += 6;
	*o = 0;
	return OK;
}

// ---- requests. Several of a game's threads may each have one waiting
#define WAITING 16
#define REQUEST 0x470  // the longest
static u32 wanted[WAITING], first, waiting;

static void finish(u32 data)
{
	REG32((data << 5) + 8) |= 1;
	answer(20, data, 0);
}

static void work(u32 unused)
{
	(void)unused;
	u32 more;
	do {
		u32 data = wanted[first];
		u8 *r = (u8 *)(data << 5);
		take_slot();
		if (!copy.left) {
			STATE_BUSY = 1;  // before we look at STATE_LOADED
			if (STATE_LOADED) look_anew();
			u32 e = W(0) == 0x80000000 ? names(r) : command(r), written = write_out();  // so that a state misses nothing
			W(4) = e ? e : written;
			STATE_BUSY = 0;
		}
		u32 n = copy.left < PART ? copy.left : PART;
		memcpy(copy.to, copy.from, n);
		copy.to += n; copy.from += n;
		more = copy.left -= n;
		give_slot();
		if (more) continue;
		// from the moment none is waiting, message() asks for work anew
		u32 old = lock();
		first = (first + 1) % WAITING;
		more = --waiting;
		unlock(old);
		finish(data);
	} while (more && !later(work, 0));
}

static void message(u32 data, u32 err)
{
	(void)err;
	if (!in_ram(data << 5, REQUEST)) {
		answer(20, data, 0);
		return;
	}
	if (waiting == WAITING || (!waiting && !later(work, 0))) {
		REG32((data << 5) + 4) = FAILED;
		finish(data);
		return;
	}
	wanted[(first + waiting++) % WAITING] = data;
}

void files_start(void)
{
	EXMEMSTAT = 0x18;  // the shortest waits: there is no real chip in the slot

	char *o = GAME_PATH;
	memcpy(o, "nand:/title/", 12); o = hex(o + 12, *(const u32 *)(HEADER + 0x234));
	*o++ = '/'; o = hex(o, *(const u32 *)(HEADER + 0x230));
	memcpy(o, "/content/00000000.app", 22);

	STATE_BUSY = 1;
	const u32 *size = (const u32 *)(HEADER + 0x238);
	u32 at = 0, room = size[0] + size[1] > 0x100000 ? 0x1000000 / 512 : 0x100000 / 512;
	for (int v = 0; v < 2; v++) {
		u32 n = size[v] / 512;
		base[v] = (room > 0x100000 / 512 ? LARGE : SAVE) + 512 * at;
		at += n;
		if (!n || at > room) continue;
		sectors[v] = n;
	}
	u32 shared = HEADER[0x20C] * 32;  // in 16 KiB
	if (shared) {
		int large = room > 0x100000 / 512 && at + shared <= room;
		base[SHARE] = large ? LARGE + 512 * at : share[0];
		sectors[SHARE] = large ? shared : sizeof share / 512;
	}
	look_anew();
	base[ALBUM] = album[0];
	sectors[ALBUM] = sizeof album / 512;
	if (format(ALBUM)) fill_album();
	STATE_BUSY = 0;
	serve(20, message);
}
