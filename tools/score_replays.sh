#!/usr/bin/env bash
set -euo pipefail

BIN="./build/projectmorse"
DEFAULT_SECONDS=45
MANIFEST=""

usage() {
    cat <<'EOF'
Usage: tools/score_replays.sh [options] <manifest.tsv>

Options:
  -b, --bin <path>       ProjectMorse binary (default: ./build/projectmorse)
  -d, --default-sec <n>  Default replay duration per row (default: 45)
  -h, --help             Show help

Manifest format (tab-separated):
  file    seconds    expected_tokens    expected_callsigns    expected_text

- `seconds` may be empty to use --default-sec.
- `expected_tokens` and `expected_callsigns` are comma-separated.
- lines beginning with `#` are ignored.
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        -b|--bin)
            BIN="$2"
            shift 2
            ;;
        -d|--default-sec)
            DEFAULT_SECONDS="$2"
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            if [[ -z "$MANIFEST" ]]; then
                MANIFEST="$1"
                shift
            else
                echo "Unexpected argument: $1" >&2
                usage
                exit 1
            fi
            ;;
    esac
done

if [[ -z "$MANIFEST" ]]; then
    usage
    exit 1
fi

if [[ ! -f "$MANIFEST" ]]; then
    echo "Manifest not found: $MANIFEST" >&2
    exit 1
fi

if [[ ! -x "$BIN" ]]; then
    echo "Binary not executable: $BIN" >&2
    exit 1
fi

printf "%-20s %7s %8s %8s %10s %10s %8s %s\n" \
    "FILE" "SEC" "TRACKS" "DECODES" "TOKENS" "CALLSIGNS" "CHAR" "BEST TRACK"
printf "%s\n" "---------------------------------------------------------------------------------------------------------------"

while IFS=$'\t' read -r file seconds tokens callsigns expected_text; do
    [[ -z "${file}" ]] && continue
    [[ "${file:0:1}" == "#" ]] && continue

    if [[ -z "${seconds}" ]]; then
        seconds="${DEFAULT_SECONDS}"
    fi

    if [[ ! -f "$file" ]]; then
        printf "%-20s %7s %8s %8s %10s %10s %8s %s\n" \
            "$file" "$seconds" "-" "-" "-" "-" "-" "MISSING FILE"
        continue
    fi

    base_name="$(basename "$file")"
    log_path="/tmp/projectmorse_score_${base_name//[^a-zA-Z0-9_.-]/_}_$$.log"

    SDL_AUDIODRIVER=dummy SDL_VIDEODRIVER=dummy timeout "${seconds}s" "$BIN" --input-file "$file" >"$log_path" 2>&1 || true

    track_count="$(rg -c "TRACK_NEW" "$log_path" || true)"
    decode_count="$(rg -c "DECODE id=" "$log_path" || true)"
    if [[ -z "$track_count" ]]; then track_count="0"; fi
    if [[ -z "$decode_count" ]]; then decode_count="0"; fi

    metrics="$(
        awk -v expected_tokens="$tokens" -v expected_calls="$callsigns" -v expected_text="$expected_text" '
        function normalize(s,    i, c, out, last_space) {
            s = toupper(s)
            out = ""
            last_space = 1
            for (i = 1; i <= length(s); ++i) {
                c = substr(s, i, 1)
                if ((c >= "A" && c <= "Z") || (c >= "0" && c <= "9")) {
                    out = out c
                    last_space = 0
                } else if (!last_space) {
                    out = out " "
                    last_space = 1
                }
            }
            sub(/^ +/, "", out)
            sub(/ +$/, "", out)
            gsub(/ +/, " ", out)
            return out
        }

        function csv_count(list,    n, tmp, i, cnt) {
            if (list == "") {
                return 0
            }
            n = split(list, tmp, /,/)
            cnt = 0
            for (i = 1; i <= n; ++i) {
                tmp[i] = normalize(tmp[i])
                if (tmp[i] != "") {
                    cnt++
                }
            }
            return cnt
        }

        function count_hits(text, list,    n, tmp, i, tok, hits) {
            if (list == "") {
                return 0
            }
            n = split(list, tmp, /,/)
            hits = 0
            for (i = 1; i <= n; ++i) {
                tok = normalize(tmp[i])
                if (tok == "") {
                    continue
                }
                if (index(" " text " ", " " tok " ") > 0) {
                    hits++
                }
            }
            return hits
        }

        function subseq_ratio(expected, got,    i, j, e_len, g_len, m, e_ch, g_ch) {
            e_len = length(expected)
            g_len = length(got)
            if (e_len == 0) {
                return 0.0
            }
            i = 1
            j = 1
            m = 0
            while (i <= e_len && j <= g_len) {
                e_ch = substr(expected, i, 1)
                g_ch = substr(got, j, 1)
                if (e_ch == g_ch) {
                    m++
                    i++
                    j++
                } else {
                    j++
                }
            }
            return m / e_len
        }

        {
            if (index($0, "DECODE id=") > 0) {
                id = ""
                if (match($0, /DECODE id=[0-9]+/)) {
                    id = substr($0, RSTART + 10, RLENGTH - 10)
                }
                start = index($0, "text='\''")
                if (id != "" && start > 0) {
                    text_part = substr($0, start + 6)
                    stop = index(text_part, "'\''")
                    if (stop > 0) {
                        txt = normalize(substr(text_part, 1, stop - 1))
                        track_text[id] = txt
                    }
                }
            }
        }

        END {
            best_id = "NA"
            best_text = ""
            best_score = -1.0
            best_len = -1

            expected_text_norm = normalize(expected_text)
            token_total = csv_count(expected_tokens)
            call_total = csv_count(expected_calls)

            for (id in track_text) {
                txt = track_text[id]
                txt_len = length(txt)
                token_hits = count_hits(txt, expected_tokens)
                score = (token_total > 0) ? (token_hits / token_total) : 0.0
                if (expected_text_norm != "") {
                    score += 0.7 * subseq_ratio(expected_text_norm, txt)
                }

                if (score > best_score || (score == best_score && txt_len > best_len)) {
                    best_score = score
                    best_len = txt_len
                    best_id = id
                    best_text = txt
                }
            }

            if (best_id == "NA") {
                print "NA\t0\t0/0\t0/0\t0.000\tNO DECODE TEXT"
                exit
            }

            token_hits = count_hits(best_text, expected_tokens)
            call_hits = count_hits(best_text, expected_calls)
            char_ratio = (expected_text_norm == "") ? 0.0 : subseq_ratio(expected_text_norm, best_text)

            token_field = token_hits "/" token_total
            call_field = call_hits "/" call_total
            if (token_total == 0) token_field = "NA"
            if (call_total == 0) call_field = "NA"

            print best_id "\t" best_len "\t" token_field "\t" call_field "\t" sprintf("%.3f", char_ratio) "\t" best_text
        }
        ' "$log_path"
    )"

    best_id="$(echo "$metrics" | cut -f1)"
    token_field="$(echo "$metrics" | cut -f3)"
    call_field="$(echo "$metrics" | cut -f4)"
    char_field="$(echo "$metrics" | cut -f5)"
    best_text="$(echo "$metrics" | cut -f6-)"
    if [[ "${#best_text}" -gt 72 ]]; then
        best_text="${best_text:0:69}..."
    fi

    printf "%-20s %7s %8s %8s %10s %10s %8s %s\n" \
        "$base_name" "$seconds" "$track_count" "$decode_count" "$token_field" "$call_field" "$char_field" "T${best_id} ${best_text}"
done < "$MANIFEST"
