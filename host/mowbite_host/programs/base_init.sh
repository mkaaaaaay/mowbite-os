#!/bin/sh
# Stands in for /sbin/init of the rootfs partition once base_write.py put a second system there: starts the first system
# of /systems/select that has a start left, else the one of the partition. Runs as PID 1 on what the kernel mounted;
# whatever fails here, the next one starts, at the end systemd of the partition.
#   /systems/<id>/    a whole system, entered with pivot_root; the partition is at /.partition in it
#   /systems/select   "<id> <starts left> <trial|kept>" per line, one start is taken off on the disk before each start
#   usr/lib/mowbite/shared in it   the folders it uses together with the others, one path per line
PATH=/usr/sbin:/usr/bin
export PATH
SYSTEMD=/usr/lib/systemd/systemd
S=/systems
# A trial nobody confirmed by then ends with a restart, whatever became of systemd.
GUARD_S=1200

say() { echo "mowbite-base: $*" > /dev/kmsg; }

# Sets id, left and state to the first system with a start left.
pick() {
    while read -r id left state; do
        case $id in *[!0-9a-f]* | '') continue ;; esac
        case $left in [1-9]) ;; *) say "no start left for $id"; continue ;; esac
        [ ! -x "$S/$id$SYSTEMD" ] || return 0
    done < $S/select
    return 1
}

# Takes one start off $1; fails when the disk does not hold it.
count() {
    while read -r a b c; do
        [ "$a" != "$1" ] || b=$((b - 1))
        echo "$a $b $c"
    done < $S/select > $S/select.new && sync $S/select.new && mv $S/select.new $S/select && sync $S || return 1
    grep -q "^$1 $2 " $S/select
}

# The folder $1 with the shared folders in it, ready for pivot_root.
prepare() {
    mount --bind "$1" "$1" && mount --make-private "$1" || return 1
    while read -r p; do
        mount --bind "/$p" "$1/$p" || { say "$p is not there"; return 1; }
    done < "$1/usr/lib/mowbite/shared"
    for p in dev proc sys run; do
        ! mountpoint -q "/$p" || mount --rbind "/$p" "$1/$p" || return 1
    done
}

guard() {
    sleep $GUARD_S
    [ -e /run/mowbite/base-confirmed ] || { sync; echo b > /proc/sysrq-trigger; }
}

[ $$ = 1 ] || exec $SYSTEMD "$@"
mountpoint -q /proc || mount -t proc proc /proc
while [ -f $S/select ] && pick && count "$id" $((left - 1)); do
    if prepare "$S/$id" && cd "$S/$id" && pivot_root . .partition; then
        say "starts $id ($state, $((left - 1)) starts left)"
        # A panic restarts. A hang does under a kernel with a watchdog, which systemd of this system then feeds.
        echo 10 > /proc/sys/kernel/panic
        [ ! -c /dev/watchdog0 ] || [ ! -f etc/systemd/system.conf.d/60-mowbite-watchdog.conf ] ||
            echo > /dev/watchdog0
        [ "$state" != trial ] || guard < /dev/null > /dev/null 2>&1 &
        exec chroot . $SYSTEMD "$@" < /dev/console > /dev/console 2>&1
    fi
    cd /
    say "$id cannot start"
    umount -R -l "$S/$id" 2> /dev/null
done
exec $SYSTEMD "$@"
