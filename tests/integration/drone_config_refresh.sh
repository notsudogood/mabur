#!/bin/sh
# bundle/S96mabur refresh: a new image replaces an /etc/mabur.toml edited
# under an older one (backed up, calibration kept), never one edited on
# this image, never with the opt-out file there.
set -eu
S96=$(dirname "$0")/../../bundle/S96mabur
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
export MABUR_CONF=$T/mabur.toml MABUR_IMAGE_CONF=$T/rom.toml MABUR_CONF_KEEP=$T/keep MABUR_CONF_BACKUP=$T \
  MABUR_CONF_EPOCH=$T/epoch
fail() { echo "FAIL: $*"; exit 1; }
run() { sh "$S96" refresh; }

printf '[radio]\nchannels = [36, 100, 116, 132]\npower_mode = "none"\nrate_walls_rel = [63, 63, 62, 45, 22, 6, 9, 5]\nlegacy_wall_rel = 63\nwall_margin_db  = 1.0\n' > "$T/rom.toml"

# 1. Missing config: the image default.
run; cmp -s "$T/rom.toml" "$T/mabur.toml" || fail "missing config not restored"
# 2. Same as the image: untouched, stamp written.
run; cmp -s "$T/rom.toml" "$T/mabur.toml.image" || fail "no stamp"
# 3. Edited on this image: kept.
sed -i 's/36, 100, 116, 132/132/' "$T/mabur.toml"
run; grep -q 'channels = \[132\]' "$T/mabur.toml" || fail "same-image edit not kept"
[ ! -e "$T/mabur.toml.old1" ] || fail "same-image edit backed up"
# 4. A new image: reset, old copy kept, calibration not in use -> not carried.
sed -i 's/36, 100/36, 104/' "$T/rom.toml"
run; cmp -s "$T/rom.toml" "$T/mabur.toml" || fail "new image did not reset"
grep -q 'channels = \[132\]' "$T/mabur.toml.old1" || fail "no backup"
# 5. Calibrated on that image, then another image: the four calibration lines carry.
sed -i -e 's/power_mode = "none"/power_mode = "offset"/' -e 's/rate_walls_rel = .*/rate_walls_rel = [60, 60, 59, 40, 20, 5, 8, 4]/' \
       -e 's/legacy_wall_rel = 63/legacy_wall_rel = 58/' -e 's/channels = .*/channels = [149]/' "$T/mabur.toml"
sed -i 's/36, 104/36, 108/' "$T/rom.toml"
run
grep -q 'power_mode = "offset"' "$T/mabur.toml" || fail "power_mode not carried"
grep -q 'rate_walls_rel = \[60, 60, 59, 40, 20, 5, 8, 4\]' "$T/mabur.toml" || fail "walls not carried"
grep -q 'legacy_wall_rel = 58' "$T/mabur.toml" || fail "legacy wall not carried"
grep -q 'channels = \[36, 108, 116, 132\]' "$T/mabur.toml" || fail "the rest is not the new default"
[ "$(grep -c rate_walls_rel "$T/mabur.toml")" = 1 ] || fail "duplicated key"
[ -e "$T/mabur.toml.old2" ] || fail "second backup missing"
# 6. A hand-set gain floor (per radio unit) carries; the image's -1 does not.
sed -i 's/36, 108/36, 110/' "$T/rom.toml"
printf 'wide_igi_floor = -1    # the image default\n' >> "$T/rom.toml"
cp "$T/rom.toml" "$T/mabur.toml"; cp "$T/rom.toml" "$T/mabur.toml.image"
sed -i 's/^wide_igi_floor *=.*/wide_igi_floor = 53/' "$T/mabur.toml"
sed -i 's/36, 110/36, 111/' "$T/rom.toml"
run
grep -q '^wide_igi_floor = 53$' "$T/mabur.toml" || fail "hand-set floor not carried"
grep -q 'channels = \[36, 111, 116, 132\]' "$T/mabur.toml" || fail "the rest is not the new default (floor)"
[ "$(grep -c wide_igi_floor "$T/mabur.toml")" = 1 ] || fail "duplicated floor key"
sed -i 's/36, 111/36, 112/' "$T/rom.toml"
sed -i 's/^wide_igi_floor *=.*/wide_igi_floor = -1/' "$T/mabur.toml"
sed -i 's/^channels = .*/channels = [157]/' "$T/mabur.toml"
run
grep -q '^wide_igi_floor = -1    # the image default$' "$T/mabur.toml" || fail "image-default floor was carried"
# 6b. An image that ships a floor (53): a drone takes it; a value set by hand
# under that image (0) carries; the shipped 53 itself is not "hand-set", so
# the next image's own value replaces it.
sed -i -e 's/36, 112/36, 120/' -e 's/^wide_igi_floor *=.*/wide_igi_floor = 53    # the image default/' "$T/rom.toml"
run
grep -q '^wide_igi_floor = 53    # the image default$' "$T/mabur.toml" || fail "the image's floor not taken"
sed -i 's/^wide_igi_floor *=.*/wide_igi_floor = 0/' "$T/mabur.toml"
sed -i 's/36, 120/36, 121/' "$T/rom.toml"
run
grep -q '^wide_igi_floor = 0$' "$T/mabur.toml" || fail "hand-set 0 under a floor-shipping image not carried"
sed -i -e 's/^wide_igi_floor *=.*/wide_igi_floor = 53/' -e 's/^channels = .*/channels = [157]/' "$T/mabur.toml"
sed -i -e 's/36, 121/36, 112/' -e 's/^wide_igi_floor *=.*/wide_igi_floor = -1    # the image default/' "$T/rom.toml"
run
grep -q '^wide_igi_floor = -1    # the image default$' "$T/mabur.toml" || fail "the shipped floor was carried as hand-set"
grep -q 'channels = \[36, 112, 116, 132\]' "$T/mabur.toml" || fail "the rest is not the new default (shipped floor)"
# 7. Opt-out: a new image leaves the edited file alone.
sed -i 's/channels = .*/channels = [157]/' "$T/mabur.toml"
sed -i 's/36, 112/36, 113/' "$T/rom.toml"
touch "$T/keep"
run; grep -q 'channels = \[157\]' "$T/mabur.toml" || fail "keep file ignored"
# 8. A clean-slate epoch (an older image's drone: no epoch recorded) wipes
# everything: calibration, a hand-set floor and the keep file go too.
cp "$T/rom.toml" "$T/mabur.toml"
sed -i -e 's/power_mode = "none"/power_mode = "offset"/' -e 's/legacy_wall_rel = 63/legacy_wall_rel = 58/' \
       -e 's/^wide_igi_floor *=.*/wide_igi_floor = 0/' -e 's/channels = .*/channels = [149]/' "$T/mabur.toml"
rm -f "$T/epoch"
n_before=$(ls "$T"/mabur.toml.old* | wc -l)
run
cmp -s "$T/rom.toml" "$T/mabur.toml" || fail "epoch wipe did not restore the exact image default"
[ ! -e "$T/keep" ] && [ -e "$T/mabur.keep.old" ] || fail "keep file not removed by the epoch wipe"
[ "$(ls "$T"/mabur.toml.old* | wc -l)" = $((n_before + 1)) ] || fail "epoch wipe made no backup"
[ -s "$T/epoch" ] || fail "epoch not recorded"
# ...once: an edit after it survives the next start on the same image.
sed -i 's/channels = .*/channels = [100]/' "$T/mabur.toml"
run; grep -q 'channels = \[100\]' "$T/mabur.toml" || fail "edit after the epoch wipe lost"
# 9. The camera preset (the GS menu's Camera tab) carries section by
# section: [venc] and [record] both have a size, and only the picture's own
# lines move. The new image's maburd is asked first (--check-config).
printf '[radio]\nchannels = [36]\n\n[venc]\nsize       = "1920x1080"   # the picture\nfps        = 60\nsensor_crop = false\nslices      = 4\n\n[record]\nfps          = 60\nsize         = "1920x1080"\n' > "$T/rom.toml"
cp "$T/rom.toml" "$T/mabur.toml"; cp "$T/rom.toml" "$T/mabur.toml.image"; rm -f "$T/keep"
sed -i -e 's/^size       = "1920x1080"   # the picture/size = "1280x720"/' -e 's/^fps        = 60/fps = 100/' \
       -e 's/^slices      = 4/slices = 3/' -e 's/^size         = "1920x1080"/size = "1280x720"/' "$T/mabur.toml"
printf '#!/bin/sh\necho "$@" >> %s/checked\nexit 0\n' "$T" > "$T/maburd-ok"; chmod +x "$T/maburd-ok"
sed -i 's/channels = \[36\]/channels = [40]/' "$T/rom.toml"
MABUR_DAEMON=$T/maburd-ok run
printf '[radio]\nchannels = [40]\n\n[venc]\nsize = "1280x720"\nfps = 100\nsensor_crop = false\nslices = 3\n\n[record]\nfps          = 60\nsize = "1280x720"\n' > "$T/want"
cmp -s "$T/want" "$T/mabur.toml" || { diff "$T/want" "$T/mabur.toml"; fail "camera preset not carried by section"; }
grep -q -- '--check-config' "$T/checked" || fail "the new maburd was not asked"
tail -1 "$T/mabur-config.log" | grep -q 'camera preset kept' || fail "no camera line in the log"
# 10. A preset the new image refuses: its default picture, the rest as usual.
sed -i 's/channels = \[40\]/channels = [44]/' "$T/rom.toml"
printf '#!/bin/sh\nexit 1\n' > "$T/maburd-no"; chmod +x "$T/maburd-no"
MABUR_DAEMON=$T/maburd-no run
cmp -s "$T/rom.toml" "$T/mabur.toml" || { diff "$T/rom.toml" "$T/mabur.toml"; fail "refused preset not dropped"; }
tail -1 "$T/mabur-config.log" | grep -q 'camera preset NOT kept' || fail "refusal not in the log"
# 11. The old image's own picture is not a choice: the new default wins.
sed -i -e 's/channels = \[44\]/channels = [48]/' -e 's/^fps        = 60/fps        = 90/' "$T/rom.toml"
sed -i 's/channels = \[44\]/channels = [149]/' "$T/mabur.toml"
MABUR_DAEMON=$T/maburd-ok run
cmp -s "$T/rom.toml" "$T/mabur.toml" || { diff "$T/rom.toml" "$T/mabur.toml"; fail "default picture was carried"; }
# 12. The image's own file. On the drone's 4.9 overlayfs an unedited
# /etc/mabur.toml reports the /rom file's inode, so cp refuses ("are the
# same file"); a hard link does the same here. Fresh overlay: no epoch, no
# stamp. The epoch must be recorded anyway, and the first edit (sed -i
# writes a new file, as an overlay write copies up) must survive.
rm -f "$T/epoch" "$T/mabur.toml.image" "$T/mabur.toml"
ln "$T/rom.toml" "$T/mabur.toml"
n_before=$(ls "$T"/mabur.toml.old* | wc -l)
run
[ -s "$T/epoch" ] || fail "same-file: epoch not recorded"
cmp -s "$T/rom.toml" "$T/mabur.toml.image" || fail "same-file: no stamp"
[ "$(ls "$T"/mabur.toml.old* | wc -l)" = "$n_before" ] || fail "same-file: backed up an unedited file"
sed -i 's/^channels = .*/channels = [161]/' "$T/mabur.toml"
run
grep -q 'channels = \[161\]' "$T/mabur.toml" || fail "same-file: the first edit was wiped"
# ...and the wipe itself, with the epoch gone but a stamp there (an older
# image's drone), also records it when the file is the image's.
rm -f "$T/epoch" "$T/mabur.toml"; ln "$T/rom.toml" "$T/mabur.toml"
run
[ -s "$T/epoch" ] || fail "same-file wipe: epoch not recorded"
tail -1 "$T/mabur-config.log" | grep -q FAILED && fail "same-file wipe reported a failure"
# 13. A drone the bug left without epoch or stamp, calibrated since its
# flash, taking a new image: the normal refresh (calibration carried), not
# the clean slate.
rm -f "$T/epoch" "$T/mabur.toml.image" "$T/mabur.toml"
printf '[radio]\nchannels = [36, 100, 116, 132]\npower_mode = "none"\nrate_walls_rel = [63, 63, 62, 45, 22, 6, 9, 5]\nlegacy_wall_rel = 63\nwall_margin_db  = 1.0\n' > "$T/rom.toml"
cp "$T/rom.toml" "$T/mabur.toml"
sed -i -e 's/power_mode = "none"/power_mode = "offset"/' -e 's/rate_walls_rel = .*/rate_walls_rel = [60, 60, 59, 40, 20, 5, 8, 4]/' "$T/mabur.toml"
sed -i 's/36, 100/36, 104/' "$T/rom.toml"
run
grep -q 'power_mode = "offset"' "$T/mabur.toml" || fail "stranded: calibration dropped"
grep -q 'rate_walls_rel = \[60, 60, 59, 40, 20, 5, 8, 4\]' "$T/mabur.toml" || fail "stranded: walls dropped"
grep -q 'channels = \[36, 104, 116, 132\]' "$T/mabur.toml" || fail "stranded: not the new default"
[ -s "$T/epoch" ] || fail "stranded: epoch not recorded"
tail -1 "$T/mabur-config.log" | grep -q 'clean slate' && fail "stranded: took the clean slate"
echo "drone config refresh: OK"
