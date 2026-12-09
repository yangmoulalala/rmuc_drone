#!/bin/sh
# Mount RV1103 MicroSD card (/dev/mmcblk1) to /mnt/sdcard for persistent flight logs.
# Supports both standard MBR (vfat/exfat/ext4) and GPT cards (via losetup offset, since
# Luckfox Pico Mini SPI-NAND kernel ships without CONFIG_EFI_PARTITION).
set -eu

MOUNT_PT=/mnt/sdcard
LOG_DIR="$MOUNT_PT/drone-logs"

is_mounted() {
    grep -q " $MOUNT_PT " /proc/mounts 2>/dev/null
}

mkdir -p "$MOUNT_PT"

if is_mounted; then
    mkdir -p "$LOG_DIR" 2>/dev/null || true
    exit 0
fi

# Luckfox Pico Mini DT marks mmc1 (ffaa0000.mmc) non-removable; if a card was inserted
# after boot, trigger a one-shot driver rebind to probe the slot.
if [ ! -b /dev/mmcblk1 ] && [ -w /sys/bus/platform/drivers/dwmmc_rockchip/bind ]; then
    if [ -e /sys/bus/platform/drivers/dwmmc_rockchip/ffaa0000.mmc ]; then
        echo ffaa0000.mmc > /sys/bus/platform/drivers/dwmmc_rockchip/unbind 2>/dev/null || true
        sleep 0.3
    fi
    echo ffaa0000.mmc > /sys/bus/platform/drivers/dwmmc_rockchip/bind 2>/dev/null || true
    i=0
    while [ ! -b /dev/mmcblk1 ] && [ "$i" -lt 20 ]; do
        sleep 0.1
        i=$((i + 1))
    done
fi

[ -b /dev/mmcblk1 ] || exit 1

try_mount_dev() {
    dev="$1"
    fs_list="${2:-vfat exfat ext4}"
    for fs in $fs_list; do
        opts="rw,noatime"
        [ "$fs" = "vfat" ] && opts="rw,noatime,flush"
        [ "$fs" = "ext4" ] && opts="rw,noatime,commit=1"
        if mount -t "$fs" -o "$opts" "$dev" "$MOUNT_PT" 2>/dev/null; then
            return 0
        fi
    done
    return 1
}

# 1. Fast-path GPT cards (kernel lacks CONFIG_EFI_PARTITION, so protective MBR p1
#    cannot expose partitions directly): prefer a journal-free vfat/exfat partition
#    (e.g. 1 GiB bootfs, mounts in ~30 ms with ZERO 35-65 s ext4 journal replay or
#    mmc1 bus stalls after unclean battery unplug!) and only fall back to ext4 if
#    no vfat/exfat partition exists with >= 64 MiB free.
if command -v fdisk >/dev/null 2>&1 && command -v losetup >/dev/null 2>&1; then
    gpt_info=$(fdisk -l /dev/mmcblk1 2>/dev/null || true)
    if printf '%s\n' "$gpt_info" | grep -qi 'GPT'; then
        sectors=$(printf '%s\n' "$gpt_info" | awk '
            $1 ~ /^[0-9]+$/ && $2 ~ /^[0-9]+$/ && $3 ~ /^[0-9]+$/ {
                if (($3 - $2) > 131072) printf "%.0f\n", $2;
            }
        ')
        # Pass A: prefer journal-free vfat/exfat GPT partition (instant mount!)
        for start_sector in $sectors; do
            offset=$((start_sector * 512))
            losetup -d /dev/loop0 2>/dev/null || true
            if losetup -o "$offset" /dev/loop0 /dev/mmcblk1 2>/dev/null; then
                if try_mount_dev /dev/loop0 "vfat exfat"; then
                    avail_kb=$(df -k "$MOUNT_PT" 2>/dev/null | awk 'NR==2 {print $4}')
                    if [ "${avail_kb:-0}" -ge 65536 ]; then
                        mkdir -p "$LOG_DIR" 2>/dev/null || true
                        exit 0
                    fi
                    umount "$MOUNT_PT" 2>/dev/null || true
                fi
                losetup -d /dev/loop0 2>/dev/null || true
            fi
        done
        # Pass B: fallback to ext4 GPT partition
        for start_sector in $sectors; do
            offset=$((start_sector * 512))
            losetup -d /dev/loop0 2>/dev/null || true
            if losetup -o "$offset" /dev/loop0 /dev/mmcblk1 2>/dev/null; then
                if try_mount_dev /dev/loop0 "ext4"; then
                    mkdir -p "$LOG_DIR" 2>/dev/null || true
                    exit 0
                fi
                losetup -d /dev/loop0 2>/dev/null || true
            fi
        done
    fi
fi

# 2. Direct mount fallback for standard MBR partition(s) or whole-disk superfloppy
for cand in /dev/mmcblk1p2 /dev/mmcblk1p1 /dev/mmcblk1; do
    [ -b "$cand" ] || continue
    if try_mount_dev "$cand"; then
        mkdir -p "$LOG_DIR" 2>/dev/null || true
        exit 0
    fi
done

exit 1
