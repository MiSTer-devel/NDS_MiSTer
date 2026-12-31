# Nintendo DS for MiSTer

A port of [openfpga-NintendoDS](https://github.com/GuardianSoul/openfpga-NintendoDS) by GuardianSoul.


## Setting up

Any MiSTer with a 32 MB SDRAM module or larger. Put these into `games/NDS`:

| File | What it is |
| --- | --- |
| `*.nds` | games |
| `boot0.rom` | DS ARM9 BIOS, 4 KB (optional) |
| `boot1.rom` | DS ARM7 BIOS, 16 KB (optional) |
| `boot2.rom` | font for DSi games, comes with the core (needed by some of them) |
| `boot1.vhd` | Image for BIOS settings storage, 256 KB blank file (optional) |

There is an open source BIOS integrated so no BIOS files are required unless you want the authentic experience. With BIOS files, *System → BIOS* still lets you choose the built-in one; it counts after a reset.

Encrypted and decrypted dumps both work.

DSi games that were sold as downloads (DSiWare) are picked like the others. They need a 64 MB SDRAM module or larger. Save states don't work with them, nor do games that need the camera.

Games up to 472 MB load directly. Full 512 MB files, such as Pokémon Black 2 and White 2, take about five minutes; a trimmed copy loads at once.

## Screens

| Setting | Choices |
| --- | --- |
| Screen Mode | Side by Side, Stacked, Toggle: one screen at a time, or HDMI + Analog: one screen on each |
| Sizes | Equal, or Large & Small |
| Primary Screen | the one that is left, shown, large, or on HDMI |
| Rotation | None, Left, Right: for games played with the DS held like a book. D-pad and cursor turn too, unless *Rotate Controls* is off |
| Gap | None, or 8 to 96 pixels between the screens |

On a CRT use Toggle: one screen fills the picture in its right shape. With a second display on HDMI, HDMI + Analog gives each its own screen. Side by Side fits both on the CRT, but narrow. The other layouts, rotation and the gap exist only on HDMI, or on analog video with `vga_scaler=1`; otherwise the analog output shows Side by Side.

## Controls

The DS's buttons are mapped as usual, and the left stick is a second D-pad. The touchscreen has a cursor: move it with the right stick or a mouse, and touch with a mouse button or the Touch button. *Touch Stick* on the Touch page swaps the two sticks. With *Return to Center* the cursor follows the stick's position and goes back to the middle when you let go; *Stick Range* sets how far it goes.

| Button | Does |
| --- | --- |
| Touch | puts the pen down |
| Swap Screen | tap: shows the other screen, or makes the other one large. Hold: only until you let go |
| Screen Mode | changes between your Screen Mode and one screen |
| Alt + D-pad | moves the cursor |
| Alt + A | touches |
| Alt + B | blows into the microphone |
| Alt + X | closes the lid while held; *System → Lid* keeps it closed |
| Alt + Y, Alt + Select | Swap Screen, Screen Mode |

## GBA slot

Some DS games look for a GBA game in the second slot. Pick its ROM under *GBA Slot*, then reset. Be aware the Pokémon games also move Pokémon out of a GBA saves. GBA games do not actually run on this core, use the GBA core for that. With no GBA game picked, the slot holds a Rumble Pak and your controller rumbles for the few games that support it. This will get more graceful in the future with Main support.
