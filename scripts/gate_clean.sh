#!/bin/bash
# Remove a gate's worktree (issue 191) once its commit has landed. `just gate-clean` runs it:
#
#     scripts/gate_clean.sh list   (#205: every gate tree with its result, age and size)
#     scripts/gate_clean.sh <commit> [notag:=true|false] [unlanded:=true|false] [dir:=<path>]
#                           [dry_run:=true|false]
#
# Arguments are name:=value, as the other recipes take them (issue 191's seventh follow-up: the
# recipe used to bind `notag=true` by position, so no flag ever arrived). A bare name=value, an
# old --flag, an unknown name or a bad value is refused (exit 2) before anything is touched.
#
# The worktree is $SCENSIM_GATE_ROOT/gate-<sha8> (default /var/tmp/$USER), or `dir:=`'s: one of
# this repository's registered worktrees whose HEAD is <commit> (a gate made with `just gate
# <commit> <dir>`); any other path is refused. It is removed only when nothing tracked changed
# in it and when either:
# - the commit is on an origin branch; or
# - it was gated before a rebase: every commit from its merge base with origin/main is
#   patch-equivalent to one on origin/main (`git cherry`: all "-"). Then the local tag
#   gate/<dir name> is set to it first, so the SHA a gate record cites stays reachable, and
#   printed. A tag of that name on another commit is refused. A commit whose patch-id changed
#   in the rebase only because docs/ context moved (another issue's index row beside its own)
#   counts as patch-equivalent: its one counterpart on origin/main (same subject, author and
#   author date) has the same patch outside docs/, context and all, and the same added and
#   removed lines inside docs/, context ignored (211's gate, 243's 9574e315). With `notag:=true` (`just gate-clean
#   <commit> notag:=true`, for a user whose own go every tag needs) it tags nothing: the
#   worktree is kept, and the `git tag` command the user could run is printed.
# - with `unlanded:=true`, a commit on no origin branch: removed when a local
#   branch or tag other than gate/* holds it (named), so nothing is orphaned; no tag.
# "Nothing tracked changed" allows a gate stopped during its submodule checkout (see sub_ok):
# named and removed with the rest, with the ref that made it safe; nothing in it is anyone's
# edit. Otherwise the worktree is kept, saying why. With `dry_run:=true` it says what it would tag
# and remove, and changes nothing.
set -euo pipefail
usage="usage: scripts/gate_clean.sh <commit> [notag:=true|false] [unlanded:=true|false] [dir:=<path>] [dry_run:=true|false]"
commit=${1:?$usage}
shift
# `list` (#205): every gate tree under the gate root, one line each, removing nothing:
#     gate-<sha8>  <ok|FAILED|none>  <age>d  <size>  removable: <why> | kept: <why>
# age from gate.txt (or the tree when it has none); "removable" is this script's own dry run
# (with unlanded:=true for a FAILED tree or one with no result: no pull request waits on it)
if [ "$commit" = list ]; then
    [ $# = 0 ] || { echo "gate-clean list takes no arguments"; echo "$usage"; exit 2; }
    root="${SCENSIM_GATE_ROOT:-/var/tmp/${USER:-$(id -un)}}"
    shopt -s nullglob
    trees=("$root"/gate-*/)
    [ ${#trees[@]} -gt 0 ] || { echo "no gate trees under $root"; exit 0; }
    now=$(date +%s)
    for d in "${trees[@]}"; do
        d=${d%/}
        head=$(git -C "$d" rev-parse --verify --quiet HEAD 2>/dev/null || true)
        [ -n "$head" ] || { printf '%s  none  ?  ?  kept: not a git worktree\n' "$(basename "$d")"; continue; }
        res=none
        stamp=$d
        if [ -f "$d/gate.txt" ]; then
            stamp=$d/gate.txt
            case $(sed -n 1p "$d/gate.txt") in
                "gate ok "*) res=ok ;;
                "gate FAILED "*) res=FAILED ;;
            esac
        fi
        age=$(( (now - $(stat -c %Y "$stamp")) / 86400 ))
        size=$(du -sh "$d" 2>/dev/null | cut -f1)
        extra=()
        [ "$res" = ok ] || extra=(unlanded:=true)
        out=$(bash "${BASH_SOURCE[0]}" "$head" "dir:=$d" "${extra[@]}" dry_run:=true 2>&1 || true)
        if grep -q '^dry run: would remove' <<< "$out"; then
            why=$(sed -n '2,$p' <<< "$out" | { grep -v '^dry run: ' || true; } | tail -1)
            verdict="removable${why:+: $why}"
        else
            verdict="kept: $(tail -1 <<< "$out")"
        fi
        printf '%s  %s  %sd  %s  %s\n' "$(basename "$d")" "$res" "$age" "$size" "$verdict"
    done
    exit 0
fi
notag=""
unlanded=""
dry=""
given=""
refuse() { echo "gate-clean: $*"; echo "$usage"; exit 2; }
for a in "$@"; do
    case $a in
        notag:=true) notag=1 ;;
        notag:=false) notag="" ;;
        unlanded:=true) unlanded=1 ;;
        unlanded:=false) unlanded="" ;;
        dry_run:=true) dry=1 ;;
        dry_run:=false) dry="" ;;
        notag:=*|unlanded:=*|dry_run:=*) refuse "'$a': ${a%%:=*}:=true or ${a%%:=*}:=false" ;;
        dir:=) refuse "dir:= needs a path" ;;
        dir:=*) given=${a#dir:=} ;;
        --notag|--unlanded) refuse "'$a' is now ${a#--}:=true" ;;
        --dir|--dir=*) refuse "'$a' is now dir:=<path>" ;;
        *:=*) refuse "unknown argument '$a' (notag:=, unlanded:=, dir:=, dry_run:=)" ;;
        *=*) refuse "'$a': arguments are name:=value (${a%%=*}:=${a#*=})" ;;
        *) refuse "unknown argument '$a' (notag:=, unlanded:=, dir:=, dry_run:=)" ;;
    esac
done
tf() { [ -n "$1" ] && echo true || echo false; }   # a flag's value as given: true or false
echo "gate-clean ${commit}: notag:=$(tf "$notag") unlanded:=$(tf "$unlanded") dir:=${given}${dry:+ dry_run:=true}"
# remove_tree: the worktree goes (a dry run says so and keeps it)
remove_tree() {
    if [ -n "$dry" ]; then echo "dry run: would remove $dir"; exit 0; fi
    git worktree remove --force "$dir"
    git worktree prune
}
# same_outside_docs <commit> <counterpart>: the patch outside docs/ the same (context and all),
# and inside docs/ the same added and removed lines (context ignored)
# per file, then sorted: git 2.34's patch-id of a whole -U0 diff can differ between two diffs
# whose every file's patch-id is the same (seen on 211's docs commit)
pids() {   # pids <commit> <U> <pathspec...>: "<file> <patch-id>" per file, at <U> lines of context
    local c=$1 u=$2 f; shift 2
    git show --format= --name-only "$c" -- "$@" | sort -u | while read -r f; do
        [ -n "$f" ] || continue
        echo "$f $(git show --format= -U"$u" "$c" -- "$f" | git patch-id --stable | awk '{print $1}')"
    done
}
same_outside_docs() {
    [ "$(pids "$1" 3 . ':(exclude)docs')" = "$(pids "$2" 3 . ':(exclude)docs')" ] &&
    [ "$(pids "$1" 0 docs)" = "$(pids "$2" 0 docs)" ]
}
# counterpart <commit> <base>: the one commit in <base>..origin/main with its subject, author
# and author date; empty when none or several
counterpart() {
    local key
    key=$(git log -1 --format='%s%x1f%an%x1f%ae%x1f%ad' --date=raw "$1")
    git log --format='%H %s%x1f%an%x1f%ae%x1f%ad' --date=raw "$2..origin/main" |
        awk -v k="$key" 'substr($0, 42) == k {print $1}' | { mapfile -t m; [ "${#m[@]}" = 1 ] && echo "${m[0]}" || true; }
}
sha=$(git rev-parse --verify --quiet "$commit^{commit}") || { echo "$commit: not a commit here"; exit 1; }
if [ -n "$given" ]; then
    [ -d "$given" ] || { echo "no directory $given"; exit 1; }
    dir=$(cd "$given" && pwd -P)
    # captured first: `git ... | grep -q` under pipefail fails when grep exits at its match
    # while git is still writing (issue 242)
    worktrees=$(git worktree list --porcelain)
    grep -qxF "worktree $dir" <<< "$worktrees" \
        || { echo "$dir is not a worktree of this repository: refused"; exit 1; }
    head=$(git -C "$dir" rev-parse HEAD)
    [ "$head" = "$sha" ] || { echo "$dir is at $head, not $sha: refused"; exit 1; }
else
    dir="${SCENSIM_GATE_ROOT:-/var/tmp/${USER:-$(id -un)}}/gate-${sha:0:8}"
    [ -d "$dir" ] || { echo "no gate worktree at $dir"; exit 1; }
fi

# sub_ok <parent> <path> <pin> <prefix>: the submodule at <parent>/<path> is an interrupted
# checkout (named on stdout) or untouched; else "kept" with the change, and 1. Interrupted:
# - no HEAD, or not its own repository yet (a clone that never checked out);
# - at its pin, its only tracked changes deletions; a nested submodule (a gitlink in its tree)
#   is checked the same way, on its own (issue 191's sixth follow-up: the recursion used to
#   apply the superproject's rule to the parent's every file);
# - at another commit that one of its refs/remotes/* contains (a clone stopped before it moved
#   to the pin; no local commit), with deletions only: no modified, added or untracked file.
sub_ok() {
    local p=$1 path=$2 pin=$3 pre=$4 sub top head l npin onref="" untracked missing=0
    sub="$p/$path"
    top=$(git -C "$sub" rev-parse --show-toplevel 2>/dev/null || true)
    if [ "$top" != "$(cd "$sub" 2>/dev/null && pwd -P)" ] \
            || ! git -C "$sub" rev-parse --verify --quiet HEAD > /dev/null; then
        echo "$pre$path: an interrupted checkout at ${pin:0:8}, not checked out at all"
        return 0
    fi
    head=$(git -C "$sub" rev-parse HEAD)
    if [ "$head" != "$pin" ]; then
        onref=$(git -C "$sub" for-each-ref --count=1 --contains "$head" --format='%(refname)' \
                refs/remotes/)
        if [ -z "$onref" ]; then
            echo "$pre$path: at ${head:0:8}, not its pin ${pin:0:8}: kept"
            return 1
        fi
        untracked=$(git -C "$sub" status --porcelain --untracked-files=all | grep -m1 '^??' || true)
        if [ -n "$untracked" ]; then
            echo "$pre$path/${untracked:3}: untracked: kept"
            return 1
        fi
    fi
    while IFS= read -r l; do
        if npin=$(git -C "$sub" ls-tree "$head" -- "${l:3}" | awk '$1 == "160000" {print $3}') \
                && [ -n "$npin" ]; then
            sub_ok "$sub" "${l:3}" "$npin" "$pre$path/" || return 1
        elif [[ ${l:0:2} == "D " || ${l:0:2} == " D" || ${l:0:2} == "DD" ]]; then
            missing=$((missing + 1))
        else
            echo "$pre$path/${l:3}: a tracked change (${l:0:2}): kept"
            return 1
        fi
    done < <(git -C "$sub" status --porcelain --untracked-files=no)
    if [ -n "$onref" ]; then
        echo "$pre$path: an interrupted checkout at ${head:0:8} (on origin: $onref), not its pin" \
             "${pin:0:8}, $missing files missing"
    elif [ "$missing" -ne 0 ]; then
        echo "$pre$path: an interrupted checkout at ${pin:0:8}, $missing files missing"
    fi
}

# clean <dir> <commit>: the gate's own tracked files unchanged, and every submodule it lists
# sub_ok; else "kept" with the change, and 1.
clean() {
    local d=$1 at=$2 line path entry
    while IFS= read -r line; do
        path=${line:3}
        entry=$(git -C "$d" ls-tree "$at" -- "$path")
        if [ "${entry%% *}" != 160000 ]; then
            echo "$path: a tracked change (${line:0:2}): kept"
            return 1
        fi
        sub_ok "$d" "$path" "$(echo "$entry" | awk '{print $3}')" "" || return 1
    done < <(git -C "$d" status --porcelain --untracked-files=no)
}
clean "$dir" "$sha" || { echo "$dir has tracked changes: kept"; exit 1; }
git fetch -q origin
if [ -z "$(git branch -r --contains "$sha")" ]; then
    base=$(git merge-base "$sha" origin/main) || { echo "$sha shares no history with origin/main: kept"; exit 1; }
    cherry=$(git cherry origin/main "$sha" "$base")
    docs_rule=""
    if [ -n "$cherry" ] && grep -q '^+' <<< "$cherry"; then
        # the second check: each "+" commit's counterpart differs only in docs/ context
        docs_rule=1
        while read -r mark c; do
            [ "$mark" = "+" ] || continue
            twin=$(counterpart "$c" "$base")
            if [ -n "$twin" ] && same_outside_docs "$c" "$twin"; then
                echo "landed rebased: ${c:0:8} equals ${twin:0:8} outside docs/, its docs/ lines" \
                     "identical with context ignored"
            else
                docs_rule=""
                break
            fi
        done <<< "$cherry"
        [ -z "$docs_rule" ] || cherry=$(echo "$cherry" | sed 's/^+ /- /')
    fi
    if [ -z "$cherry" ] || grep -q '^+' <<< "$cherry"; then
        if [ -z "$unlanded" ]; then
            echo "$sha is on no origin branch, nor all patch-equivalent on origin/main: kept" \
                 "(unlanded:=true removes it when a local branch or tag holds $sha)"
            exit 1
        fi
        # only the main repository's branches and tags; never gate-clean's own gate/* tags
        keeper=$(git for-each-ref --contains "$sha" --format='%(refname)' refs/heads/ refs/tags/ \
                 | grep -v '^refs/tags/gate/' | head -1 || true)
        if [ -z "$keeper" ]; then
            echo "$sha is on no origin branch and in no local branch or tag (gate/* tags do not" \
                 "count): kept"
            exit 1
        fi
        remove_tree
        echo "removed $dir: $sha unlanded, kept by $keeper"
        exit 0
    fi
    tag="gate/$(basename "$dir")"
    if [ -n "$notag" ]; then
        echo "$sha landed rebased (every commit patch-equivalent on origin/main), but notag:"
        echo "kept $dir; to tag the SHA its gate cites and then remove it, run:"
        echo "  git tag $tag $sha && just gate-clean $sha${given:+ dir:=$dir}"
        exit 1
    fi
    if have=$(git rev-parse --verify --quiet "refs/tags/$tag^{commit}"); then
        [ "$have" = "$sha" ] || { echo "tag $tag is on $have, not $sha: kept"; exit 1; }
    elif [ -n "$dry" ]; then
        echo "dry run: would tag $tag -> $sha"
    else
        git tag "$tag" "$sha"
    fi
    [ -n "$dry" ] || echo "$sha landed rebased (every commit patch-equivalent on origin/main): tag $tag -> $sha"
fi
remove_tree
echo "removed $dir"
