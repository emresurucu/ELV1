#!/bin/sh
# Check that the player's time-critical functions were linked into internal RAM.
# IRAM_ATTR on a function has no effect if the compiler inlines it into a caller that runs from flash.
# Usage, after idf.py build: ./check_iram.sh [build/elv1_player.elf]
elf=${1:-build/elv1_player.elf}
symbols=$(xtensa-esp32s3-elf-nm -C "$elf") || exit 2
bad=0
for name in screen_task on_bounce_empty ui_draw_line elv_next_frame elv_rgb565 yuv_chroma_line yuv_rgb_line \
            decode_frame elv::tile_dma_read elv::tile_dma_read_done elv::tile_dma_write elv::tile_dma_finish; do
  address=$(echo "$symbols" | sed -nE "s/^([0-9a-f]{8}) [tT] $name(\(.*)?\$/\1/p" | head -n 1)
  case $address in
    403[789a-d]*) ;;
    "") echo "$name: not found"; bad=1 ;;
    *) echo "$name: 0x$address is not internal RAM"; bad=1 ;;
  esac
done
[ $bad = 0 ] && echo "all in internal RAM"
exit $bad
