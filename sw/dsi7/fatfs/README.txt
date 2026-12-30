FatFs R0.15 w/patch1 by ChaN, http://elm-chan.org/fsw/ff/ (LICENSE.txt). Changed here: line ends, the options in
ffconf.h, and in ff.c check_fs() takes volumes from 16 sectors up, not 128: a DSi's save of 16 KiB has 27.
