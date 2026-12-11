#!/system/bin/sh
# patches.sh — firmware patches (VKP) for EL71, chosen in the app («Патчи»); runner side: runner/include/rtpatch.h.
# Called as 'el71.sh card patch ARGS' (the app's service El71: ARGS only A-Z a-z 0-9 space . _ - + /).
# Folder $D = /data/local/el71n/patches: vkp/NAME.vkp (+ NAME.vkp.sha = git blob sha of the downloaded version),
# index.txt (NAME SHA SIZE, from the last refresh), enabled.txt (ticked, in apply order), status.txt (last EL71 start,
# written by el71run), compat.txt (every patch alone against this image: applied|builtin|skipped REASON), sync.state.
#   refresh            download / update the list and the changed .vkp files from GitHub in the background
#                      (siemens-mobile-hacks/patches, patches/EL71v45; contents API: 60 requests/h, one per refresh)
#   state              one line: idle | running I/N | done ... | error ...
#   index              NAME SHA SIZE EN   (EN 1 = ticked), one per line
#   hdr FROM COUNT     NAME BASE64(first 1 KB of the file: the VKP header, cp1251) for index lines FROM..FROM+COUNT-1
#   hdrf NAME          NAME BASE64(first 6 KB of the file)
#   compat             compat.txt (recomputed when missing or older than the image / the patch files)
#   on NAME | off NAME tick / untick; 'on' first checks NAME together with the ticked ones (el71run --rtpatch-check)
#                      and refuses it unless it applies; prints the check line ("NAME applied|builtin|skipped ...")
#   status             status.txt of the last EL71 start (+ "enabled N")
#   check              dry run of the ticked set against the current working copy
P=/data/local/el71n
D=$P/patches
API=https://api.github.com/repos/siemens-mobile-hacks/patches/contents/patches/EL71v45
RAW=https://raw.githubusercontent.com/siemens-mobile-hacks/patches/main/patches/EL71v45
UA="User-Agent: el71-native-patches"
mkdir -p $D/vkp
cd $D || exit 1
WORK=${EL71_WORK:-$P/user.work}
IMG=$P/img/el71-native.bin

okname() { case "$1" in ''|*..*|*/*|*[!A-Za-z0-9._+-]*) return 1 ;; esac; case "$1" in *.vkp) return 0 ;; esac; return 1; }
st() { echo "$*" > $D/sync.state.tmp && mv -f $D/sync.state.tmp $D/sync.state; }
# curl with the system CA store, else the bundle shipped with el71-native (cacert.pem, tools/el71-phone.sh install)
cget() {   # URL OUT
    curl -fsSL --connect-timeout 20 --max-time 300 -H "$UA" -o "$2" "$1" 2>$D/curl.err && return 0
    [ -f $D/cacert.pem ] && curl -fsSL --cacert $D/cacert.pem --connect-timeout 20 --max-time 300 -H "$UA" -o "$2" "$1" 2>$D/curl.err
}
check() {  # LIST (comma-separated | - | @all): el71run dry run
    # through a link with another name: el71.sh / runh.sh / the service look for a process "el71run" (= EL71 running)
    # (EL71_RTP_RUNNER, e.g. from el71.conf: another runner binary for tests)
    R=${EL71_RTP_RUNNER:-$P/el71run}
    [ "$(readlink $D/rtpcheck 2>/dev/null)" = "$R" ] || ln -sf "$R" $D/rtpcheck
    EL71_PATCHES=$D $D/rtpcheck --image $IMG --flash-work $WORK --rtpatch-check "$1" 2>/dev/null
}
have_init() {   # have.txt from the .sha files (older layout / first use)
    [ -s $D/have.txt ] || for f in vkp/*.vkp.sha; do [ -f "$f" ] && n=${f#vkp/} && echo "${n%.sha} $(cat $f)"; done > $D/have.txt
}
compat_fresh() {
    [ -s $D/compat.txt ] || return 1
    [ $D/compat.txt -nt $IMG ] || return 1
    [ $D/compat.txt -nt $D/index.txt ] || return 1
    return 0
}

sync() {
    st "running list"
    if ! cget "$API" $D/list.json.tmp; then
        st "error list: $(head -c 160 $D/curl.err | tr '\n' ' ')"; exit 1
    fi
    # JSON array of {name, path, sha, size, url, html_url, git_url, download_url, type, _links}: one field per line
    # (names and URLs have no commas), then name / sha / size up to the "type" of each entry
    tr ',' '\n' < $D/list.json.tmp | awk -F'"' '/"name":/ { n = $4 } /"sha":/ { s = $4 } /"size":/ { z = $3; gsub(/[^0-9]/, "", z) }
               /"type":/ { if ($4 == "file" && n ~ /\.vkp$/) print n, s, z }' > $D/index.new
    N=$(wc -l < $D/index.new)
    [ "$N" -gt 0 ] || { st "error list: no .vkp in the reply"; exit 1; }
    # changed files (have.txt: NAME SHA of the files in vkp/): awk, not a process per file (mksh on the 2780 is slow)
    have_init
    awk 'NR == FNR { h[$1] = $2; next } $1 ~ /^[A-Za-z0-9._+-]+\.vkp$/ && h[$1] != $2 { print $1, $2 }' $D/have.txt $D/index.new > $D/need.txt
    T=$(wc -l < $D/need.txt); I=0; E=0
    rm -rf $D/dl; mkdir -p $D/dl
    while [ $I -lt $T ]; do
        st "running $I/$T"
        : > $D/dl/cfg
        sed -n "$((I + 1)),$((I + 40))p" $D/need.txt | while read -r n s; do
            printf 'url = "%s/%s"\noutput = "%s/dl/%s"\n' "$RAW" "$n" "$D" "$n" >> $D/dl/cfg
        done
        curl -sSL --connect-timeout 20 --max-time 600 -H "$UA" -K $D/dl/cfg 2>$D/curl.err ||
            { [ -f $D/cacert.pem ] && curl -sSL --cacert $D/cacert.pem --connect-timeout 20 --max-time 600 -H "$UA" -K $D/dl/cfg 2>$D/curl.err; }
        sed -n "$((I + 1)),$((I + 40))p" $D/need.txt | while read -r n s; do
            if [ -s dl/$n ] && ! head -c 200 dl/$n | grep -q '^404: Not Found'; then
                mv -f dl/$n vkp/$n && echo "$s" > vkp/$n.sha && echo "$n $s" >> $D/have.txt
                echo "$n $(head -c 1024 vkp/$n | base64 | tr -d '\n')" > vkp/$n.hdr
            fi
        done
        I=$((I + 40))
    done
    rm -rf $D/dl
    # have.txt: last line per name wins; failed = listed files without the listed sha
    awk '{ h[$1] = $2 } END { for (n in h) print n, h[n] }' $D/have.txt > $D/have.tmp && mv -f $D/have.tmp $D/have.txt
    E=$(awk 'NR == FNR { h[$1] = $2; next } h[$1] != $2' $D/have.txt $D/index.new | wc -l)
    # files no longer in the list: removed unless ticked
    awk 'NR == FNR { k[$1] = 1; next } !($1 in k) { print $1 }' $D/index.new $D/have.txt | while read -r n; do
        grep -qx "$n" $D/enabled.txt 2>/dev/null && continue
        rm -f "vkp/$n" "vkp/$n.sha" "vkp/$n.hdr"
        grep -v "^$n " $D/have.txt > $D/have.tmp; mv -f $D/have.tmp $D/have.txt
    done
    # headers of all listed files in list order, for 'hdr' (one sed instead of 3 processes per file)
    while read -r n s z; do [ -f vkp/$n.hdr ] || echo "$n $(head -c 1024 vkp/$n 2>/dev/null | base64 | tr -d '\n')" > vkp/$n.hdr; done < $D/index.new
    awk '{ print "vkp/" $1 ".hdr" }' $D/index.new | xargs cat > $D/hdr.txt 2>/dev/null
    mv -f $D/index.new $D/index.txt
    rm -f $D/list.json.tmp
    st "running check"
    check @all > $D/compat.tmp && mv -f $D/compat.tmp $D/compat.txt
    st "done n=$N new=$T failed=$E $(date '+%F %T')"
}

case "${1:-}" in
refresh)
    if [ -f $D/sync.pid ] && kill -0 "$(cat $D/sync.pid)" 2>/dev/null; then echo "running"; exit 0; fi
    st "running start"
    setsid nohup sh $P/patches.sh sync </dev/null >$D/sync.log 2>&1 &
    echo $! > $D/sync.pid
    echo "started"
    ;;
sync) sync ;;
state)
    S=$(cat $D/sync.state 2>/dev/null || echo idle)
    case "$S" in running*) [ -f $D/sync.pid ] && kill -0 "$(cat $D/sync.pid)" 2>/dev/null || S="error interrupted ($S)" ;; esac
    echo "$S"
    ;;
index)
    [ -f $D/index.txt ] || exit 0
    touch $D/enabled.txt
    have_init
    awk 'FILENAME == ARGV[1] { e[$1] = 1; next } FILENAME == ARGV[2] { h[$1] = $2; next }
         { print $1, $2, $3, ($1 in e) ? 1 : 0, (h[$1] == $2) ? 1 : 0 }' $D/enabled.txt $D/have.txt $D/index.txt
    ;;
hdr)
    F=${2:-1}; C=${3:-100}
    case "$F$C" in *[!0-9]*) echo "error: hdr FROM COUNT"; exit 1 ;; esac
    if [ -f $D/hdr.txt ]; then sed -n "${F},$((F + C - 1))p" $D/hdr.txt
    else sed -n "${F},$((F + C - 1))p" $D/index.txt | while read -r n s z; do
        [ -f vkp/$n ] && echo "$n $(head -c 1024 vkp/$n | base64 | tr -d '\n')"
    done; fi
    ;;
hdrf)               # one file's header, up to 6 KB (details view)
    okname "${2:-}" && [ -f vkp/$2 ] && echo "$2 $(head -c 6144 vkp/$2 | base64 | tr -d '\n')"
    ;;
compat)
    compat_fresh || { check @all > $D/compat.tmp && mv -f $D/compat.tmp $D/compat.txt; }
    cat $D/compat.txt
    ;;
on)
    okname "${2:-}" || { echo "error: bad name"; exit 1; }
    [ -f vkp/$2 ] || { echo "$2 skipped missing: not downloaded"; exit 0; }
    if grep -qx "$2" $D/enabled.txt 2>/dev/null; then echo "$2 enabled"; exit 0; fi
    L=$(grep -v '^ *$' $D/enabled.txt 2>/dev/null | tr '\n' ',')
    R=$(check "$L$2" | grep "^$2 ")
    echo "$R"
    case "$R" in "$2 applied"*) echo "$2" >> $D/enabled.txt; echo "enabled $2" ;; esac
    ;;
off)
    okname "${2:-}" || { echo "error: bad name"; exit 1; }
    [ -f $D/enabled.txt ] && grep -vx "$2" $D/enabled.txt > $D/enabled.tmp; mv -f $D/enabled.tmp $D/enabled.txt 2>/dev/null
    echo "disabled $2"
    ;;
status)
    [ -f $D/status.txt ] && cat $D/status.txt
    echo "enabled $(grep -c . $D/enabled.txt 2>/dev/null || echo 0)"
    ;;
check)
    L=$(grep -v '^ *$' $D/enabled.txt 2>/dev/null | tr '\n' ',')
    [ -n "$L" ] && check "${L%,}"
    ;;
*) sed -n '2,20p' $0; exit 1 ;;
esac
