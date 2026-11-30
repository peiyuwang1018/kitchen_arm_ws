#!/bin/bash
# One-off repository tidy-up (2026-11-30): make `main` the only code branch.
#
#   bash scripts/repo_tidy.sh            # dry run: print what would happen
#   bash scripts/repo_tidy.sh --apply    # do it (pushes to origin)
#
# What it does:
#   1. checks that the lab chain is linear on top of origin/main;
#   2. tags the old main as v0.3-5dof-lift (last version with the lift column);
#   3. fast-forwards main to the source branch and pushes it;
#   4. pushes the handbook branch (if given) to gh-pages;
#   5. archives unmerged local branches as archive/<name> tags and pushes them;
#   6. deletes the remote lab/* branches and every local branch whose commits
#      are already in main or gh-pages;
#   7. removes tmp/* branches and stray refs/codex/* refs.
# Nothing is deleted before its commits are reachable from main, gh-pages or
# an archive tag.
set -euo pipefail

APPLY=false
SOURCE="lab/console-no-lift"
WIKI="tmp/wiki"
for arg in "$@"; do
    case "${arg}" in
        --apply) APPLY=true ;;
        --source=*) SOURCE="${arg#--source=}" ;;
        --wiki=*) WIKI="${arg#--wiki=}" ;;
        *) echo "unknown argument: ${arg}"; exit 2 ;;
    esac
done

run() {
    echo "+ $*"
    if [[ "${APPLY}" == "true" ]]; then
        "$@"
    fi
}

is_ancestor() { git merge-base --is-ancestor "$1" "$2" 2>/dev/null; }
has_ref() { git rev-parse --verify --quiet "$1" >/dev/null; }

cd "$(git rev-parse --show-toplevel)"
[[ "${APPLY}" == "true" ]] || echo "DRY RUN: nothing is changed. Re-run with --apply."

if ! git diff --quiet || ! git diff --cached --quiet; then
    echo "Tracked files have uncommitted changes. Commit or stash them first:"
    git status --short --untracked-files=no
    exit 1
fi

echo "== fetch"
git fetch --prune origin

has_ref "${SOURCE}" || { echo "missing branch ${SOURCE}"; exit 1; }
is_ancestor origin/main "${SOURCE}" || {
    echo "origin/main is not an ancestor of ${SOURCE}; stop and ask before merging."
    exit 1
}
echo "main will move: $(git rev-parse --short origin/main) -> $(git rev-parse --short "${SOURCE}")"
git log --oneline origin/main.."${SOURCE}"

echo "== 1. tag the last version with the lift column"
if has_ref refs/tags/v0.3-5dof-lift; then
    echo "tag v0.3-5dof-lift already exists"
else
    run git tag -a v0.3-5dof-lift origin/main -m "Last 5-DOF version with the lift column (course demo)"
fi

echo "== 2. fast-forward main"
if [[ "$(git branch --show-current)" == "main" ]]; then
    run git merge --ff-only "${SOURCE}"
else
    run git branch -f main "${SOURCE}"
fi
run git push origin main
run git branch --set-upstream-to=origin/main main

echo "== 3. handbook"
if has_ref "${WIKI}"; then
    if is_ancestor origin/gh-pages "${WIKI}"; then
        run git push origin "${WIKI}:gh-pages"
    else
        echo "${WIKI} does not contain origin/gh-pages; not pushing it"
    fi
else
    echo "no ${WIKI} branch; skipping"
fi

# Branches checked out in another worktree (e.g. the handbook checkout) are
# kept; the first block of the listing is this checkout itself.
mapfile -t WORKTREE_BRANCHES < <(
    git worktree list --porcelain | awk '/^worktree /{n++} n>1 && /^branch /{sub("refs/heads/","",$2); print $2}'
)
keep_branch() {
    local branch="$1" other
    [[ "${branch}" == "main" || "${branch}" == "gh-pages" ]] && return 0
    for other in "${WORKTREE_BRANCHES[@]}"; do
        [[ "${branch}" == "${other}" ]] && return 0
    done
    return 1
}

echo "== 4. archive unmerged local branches, delete merged ones"
main_ref="${SOURCE}"
pages_ref="origin/gh-pages"
has_ref "${WIKI}" && pages_ref="${WIKI}"
archive_tags=()
while IFS= read -r branch; do
    [[ "${branch}" == "${SOURCE}" ]] && continue
    [[ "${branch}" == tmp/* ]] && continue
    keep_branch "${branch}" && continue
    if is_ancestor "${branch}" "${main_ref}" || is_ancestor "${branch}" "${pages_ref}"; then
        echo "merged: ${branch}"
    else
        tag="archive/${branch//\//-}"
        echo "unmerged: ${branch} -> tag ${tag}"
        if ! has_ref "refs/tags/${tag}"; then
            run git tag -a "${tag}" "${branch}" -m "Archived branch ${branch} (repository tidy-up 2026-11-30)"
        fi
        archive_tags+=("${tag}")
    fi
done < <(git for-each-ref --format='%(refname:short)' refs/heads/)

run git push origin v0.3-5dof-lift "${archive_tags[@]}"

echo "== 5. delete remote lab branches"
for remote_branch in lab/tracking-recordings lab/gravity-compensation lab/console-no-lift; do
    if has_ref "origin/${remote_branch}"; then
        if is_ancestor "origin/${remote_branch}" "${main_ref}"; then
            run git push origin --delete "${remote_branch}"
        else
            echo "origin/${remote_branch} has commits outside main; keeping it"
        fi
    fi
done

echo "== 6. delete local branches (all reachable from main, gh-pages or a tag)"
if [[ "$(git branch --show-current)" != "main" ]]; then
    run git switch main
fi
while IFS= read -r branch; do
    if keep_branch "${branch}"; then
        echo "keeping ${branch}"
        continue
    fi
    run git branch -D "${branch}"
done < <(git for-each-ref --format='%(refname:short)' refs/heads/)
while IFS= read -r ref; do
    run git update-ref -d "${ref}"
done < <(git for-each-ref --format='%(refname)' refs/codex/)
run git fetch --prune origin

echo "== result"
if [[ "${APPLY}" == "true" ]]; then
    git branch -a
    git tag --list 'v*' 'archive/*'
    echo "Now rebuild once: colcon build --packages-select remibot_console remibot_bringup"
else
    echo "Dry run finished. Check the plan above, then run with --apply."
fi
