# Release checklist for v0.2.0-rc.1

The candidate and its package preserve `private: true` pending publication approval. Read-only checks of names, tags, releases and repository permissions apply at the time of the check. Recheck just before each publication step. Run these steps in order in the same shell after the maintainer authorizes the applicable operation. Stop on an unexpected exit code or changed prerequisite.

## 1. Prepare the release candidate branch

**Prerequisites.** Complete the local publication gate. Resolve or explicitly accept any open result. Obtain authorization for the release branch, commit, push and review. Confirm the approved file manifest describes this checkout and that the branch name is unused.

```sh
repo=WIKKIwk/DrivePhysicsLab
version=0.2.0-rc.1
tag="v$version"
rc_branch="codex/release/$tag"
branch_ref="refs/heads/$rc_branch"
git fetch --no-tags origin refs/heads/main:refs/remotes/origin/main
test "$(git rev-parse HEAD)" = "$(git rev-parse origin/main)"
remote_branch="$(git ls-remote --heads origin "$branch_ref")"
test -z "$remote_branch"
git switch -c "$rc_branch"
```

**If blocked.** Reconcile a changed base with the maintainer, regenerate the audit and rerun the tests. If a branch already exists, inspect its SHA and ownership before choosing to continue.

## 2. Review, test and commit the exact candidate

**Prerequisites.** For a GitHub-only prerelease retain `private: true`. For the combined GitHub and npm release, obtain npm publication authorization and verify the intended npm identity before removing the guard. Resolve any name conflict first. Only do the following metadata edit in the combined path.

```sh
npm whoami --registry=https://registry.npmjs.org
npm pkg delete private
npm install --package-lock-only --ignore-scripts --no-audit --no-fund
```

Build and test the actual candidate. Recompute the audit if the guard was removed or any other input changed.

```sh
npm ci
npm test
npm run test:stress
npx playwright install chromium
npm run test:browser
mkdir -p artifacts
npm pack --json --pack-destination artifacts > "artifacts/npm-pack-$version.json"
archive="artifacts/drive-physics-lab-$version.tgz"
npm run test:sdk -- "$archive"
shasum -a 512 "$archive"
```

Use the reviewed line-delimited publication manifest at `artifacts/publication-gate/commit-files.txt`. Review count and changes before committing.

```sh
manifest=artifacts/publication-gate/commit-files.txt
git --literal-pathspecs add --pathspec-from-file="$manifest"
git diff --cached --check
git diff --cached --name-only | LC_ALL=C sort > artifacts/staged-release-files.txt
LC_ALL=C sort "$manifest" > artifacts/approved-release-files.txt
diff -u artifacts/approved-release-files.txt artifacts/staged-release-files.txt
git diff --cached --stat
git commit -m "Prepare DrivePhysicsLab v0.2.0-rc.1 SDK release candidate"
candidate_sha="$(git rev-parse HEAD)"
```

**If blocked.** Correct the underlying failure and rerun the checks. Unexpected staged paths or a changed tarball require a new manifest review. Keep generated archives, probes, logs and dependency directories in ignored paths.

## 3. Push the branch and qualify hosted CI

```sh
git push --set-upstream origin "HEAD:$branch_ref"
test "$(git ls-remote --heads origin "$branch_ref" | cut -f1)" = "$candidate_sha"

candidate_run="$(gh run list --repo "$repo" --event push --commit "$candidate_sha" \
  --json databaseId,workflowName,headBranch \
  --jq 'map(select(.workflowName=="CI" and .headBranch=="codex/release/v0.2.0-rc.1")) | .[0].databaseId // empty')"
test -n "$candidate_run" && gh run watch "$candidate_run" --repo "$repo" --exit-status
gh run view "$candidate_run" --repo "$repo" --json headSha,status,conclusion,jobs
```

**Prerequisites.** Verify the exact branch ref and full SHA. CI allows pushes to the single RC branch and `main`, with read-only repository content access. The branch does not deploy Pages while Pages uses `main`.

**If blocked.** If a run has not appeared, repeat the read-only listing after registration. Check Actions settings, runner availability and the branch filter. A failed job can be inspected with `gh run view "$candidate_run" --repo "$repo" --log-failed`. Fix the candidate, push normally, and require checks on the new SHA. Avoid force pushes and approvals based on older runs.

## 4. Review and merge

```sh
gh pr create --repo "$repo" --base main --head "$rc_branch" --draft \
  --title "DrivePhysicsLab v0.2.0-rc.1 SDK release candidate" \
  --body-file artifacts/publication-gate/pr-body.md
pr_number="$(gh pr view "$rc_branch" --repo "$repo" --json number --jq .number)"
gh pr diff "$pr_number" --repo "$repo"
gh pr checks "$pr_number" --repo "$repo" --watch
test "$(gh pr view "$pr_number" --repo "$repo" --json headRefOid --jq .headRefOid)" = "$candidate_sha"
gh pr ready "$pr_number" --repo "$repo"
# After maintainer review and approval:
gh pr merge "$pr_number" --repo "$repo" --squash --match-head-commit "$candidate_sha"
```

**Prerequisites.** Obtain PR and merge approval, use the prepared body file, confirm squash merge is enabled, and require approval of the exact candidate even if automatic branch protection does not enforce checks. Merging changes `main` and may trigger a Pages deploy before the prerelease is published.

**If blocked.** Leave the PR open. If the base changes or there are merge conflicts, reconcile them through the release branch and requalify the candidate. Stop if the reviewed head SHA or PR checks no longer match.

## 5. Verify the final release SHA and archive

```sh
git fetch --no-tags origin refs/heads/main:refs/remotes/origin/main
release_sha="$(gh pr view "$pr_number" --repo "$repo" --json mergeCommit --jq '.mergeCommit.oid')"
test -n "$release_sha"
test "$(git rev-parse origin/main)" = "$release_sha"
git diff --exit-code "$candidate_sha" "$release_sha" --

release_run="$(gh run list --repo "$repo" --event push --commit "$release_sha" \
  --json databaseId,workflowName,headBranch \
  --jq 'map(select(.workflowName=="CI" and .headBranch=="main")) | .[0].databaseId // empty')"
test -n "$release_run" && gh run watch "$release_run" --repo "$repo" --exit-status
gh run view "$release_run" --repo "$repo" --json headSha,status,conclusion,jobs

release_dir="$(mktemp -d)"
git worktree add --detach "$release_dir" "$release_sha"
(
  cd "$release_dir"
  npm ci
  mkdir -p artifacts
  npm pack --json --pack-destination artifacts > "artifacts/npm-pack-$version.json"
  npm run test:sdk -- "artifacts/drive-physics-lab-$version.tgz"
  shasum -a 512 "artifacts/drive-physics-lab-$version.tgz"
)
archive="$release_dir/artifacts/drive-physics-lab-$version.tgz"
```

**Prerequisites.** All required jobs have succeeded for the final `main` SHA. Verify the packed file list, MIT and Apache notices, and the SHA-512 values against the pack manifest. Verify the Pages deployment for this SHA if the release notes link deployment-specific changes. Keep the release worktree and archive until publication and post-publication checks are complete.

**If blocked.** Stop before tagging. A mismatch in candidate and final trees requires a fresh verification and maintainer review. If the final CI run is delayed, repeat the listing.

## 6. Create and push the Git tag

```sh
git check-ref-format "refs/tags/$tag"
test -z "$(git tag --list "$tag")"
remote_tag="$(git ls-remote --tags origin "refs/tags/$tag" "refs/tags/$tag^{}")"
test -z "$remote_tag"
release_collision="$(gh api "repos/$repo/releases" --paginate --jq ".[] | select(.tag_name == \"$tag\") | .tag_name")"
test -z "$release_collision"
git tag -a "$tag" "$release_sha" -m "DrivePhysicsLab $version"
test "$(git rev-parse "$tag^{}")" = "$release_sha"
git push origin "refs/tags/$tag"
test "$(git ls-remote --tags origin "refs/tags/$tag^{}" | cut -f1)" = "$release_sha"
```

**Prerequisites.** Separate tag authorization, authenticated write access, successful final CI, and an empty output from the release collision query. If npm publication is part of the approved plan, recheck npm identity and registry status before creating the tag.

**If blocked.** Stop on a collision or a tag pointing at a different SHA. If the push outcome is unclear, query the remote peeled tag. Leave any public tag in place pending maintainer resolution.

## 7. Create the GitHub prerelease

```sh
gh release create "$tag" "$archive" --repo "$repo" --verify-tag --prerelease --latest=false \
  --title "DrivePhysicsLab $version" --notes-file "$release_dir/docs/releases/$version.md"
gh release view "$tag" --repo "$repo" --json tagName,isPrerelease,isDraft,assets,url
```

**Prerequisites.** Separate release authorization, verified remote tag and the SHA-verified archive. Read the notes and check attribution before creating the prerelease.

**If blocked.** Inspect any existing prerelease, its tag and asset checksum. A failed upload after release creation may leave a prerelease record. Coordinate repair with the maintainer and keep the tagged commit.

## 8. Publish to npm using the next dist-tag

```sh
npm whoami --registry=https://registry.npmjs.org
npm view "drive-physics-lab@$version" version --registry=https://registry.npmjs.org
# For a first publication, the version lookup must return E404. Resolve all other errors first.
npm publish "$archive" --registry=https://registry.npmjs.org --access public --tag next
npm view "drive-physics-lab@$version" version dist.integrity --registry=https://registry.npmjs.org
npm dist-tag ls drive-physics-lab --registry=https://registry.npmjs.org
```

**Prerequisites.** Separate npm publication approval, an authenticated account authorized for the first publish or listed ownership if the name has appeared, registry 2FA, and the exact archive from the green final SHA with the publish guard removed in the reviewed commit. Compare registry integrity with the pack manifest and verify that `next` is `$version`. A public 404 indicates there was no visible package or version at check time. The registry decides reservation and publishing eligibility. [npm publication reference](https://docs.npmjs.com/cli/v11/commands/npm-publish/) · [npm two-factor policy](https://docs.npmjs.com/requiring-2fa-for-package-publishing-and-settings-modification/)

**If blocked.** Keep the GitHub prerelease at its verified SHA. For authorization or 2FA errors use an approved npm identity. For a reserved or already claimed package, obtain maintainer approval for a scoped name and reverify the package. If a network error follows submission, inspect version and integrity before retrying.
