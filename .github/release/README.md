# RC release pipeline

A release starts when a maintainer **pushes a version tag**. `release_rc.yml` prepares
a draft, then builds and uploads the platforms with missing files. The `-citest`
suffix is reserved for an explicit, manually started rehearsal.

| Event | Workflow | Result |
| --- | --- | --- |
| Push of a new version tag except `*-test*` and `*-citest*` | `release_rc.yml` | Stops before creating a draft or building any platform if production signing is disabled |
| Push of `n.n.n.n-citest` | None | Reserves the exact commit for a rehearsal |
| Manual **RC release orchestrator** with `test_signing` checked | `release_rc.yml` | Test-signed `-citest` draft, never for publication |
| Push to branch `rc` | `ci_rc.yml` | Five unsigned RC builds as Actions artifacts; no tag, no draft, read-only |
| Push to `debug_win`, or manual run | `ccpp_win_rc.yml` | Unsigned Windows RC diagnostic |
| Push to `rc-macintel`, or manual run of a macOS/Linux RC workflow | that workflow | Unsigned diagnostic of one target |

## Version and files

The version is `SLIC3R_RC_VERSION_DOTS` + `SLIC3R_VERSION_TAG` with `+UNKNOWN` removed.
For example, `2.7.63.0` and `-beta+UNKNOWN` produce tag `2.7.63.0-beta` and:

| Platform | Release files |
| --- | --- |
| Windows | `SuperSlicer_2.7.63.0-beta_win64.zip`, `SuperSlicer_2.7.63.0-beta_win64.msi` |
| macOS Intel | `SuperSlicer_2.7.63.0-beta_macos.dmg` |
| macOS ARM | `SuperSlicer_2.7.63.0-beta_macos_arm.dmg` |
| Linux GTK3 | `SuperSlicer-ubuntu_22.04-2.7.63.0-beta.AppImage`, `SuperSlicer_2.7.63.0-beta_linux64.tgz` |
| Linux GTK2 | `SuperSlicer-ubuntu_22.04-gtk2-2.7.63.0-beta.AppImage` |

Release names have **no date**. Nightly version/date handling is unchanged: those
workflows can replace `+UNKNOWN` with the date as before. Internal EXE/DLL names and
package layout are not changed; the portable ZIP still has a single named root folder.
DMG/MSI/AppImage/TGZ files are uploaded directly as release assets, without the ZIP
envelope used by GitHub Actions' artifact storage. Extra TGZ diagnostics remain
available in the individual macOS/GTK2 build artifacts.

## Rehearse a release with the test certificate

1. Deploy these workflows to the default branch first. On a temporary branch,
   set `version.inc` to a **new, unused** test version, for example
   `SLIC3R_RC_VERSION` = `2,7,63,6`, `SLIC3R_RC_VERSION_DOTS` = `2.7.63.6` and
   `SLIC3R_VERSION_TAG` = `-citest+UNKNOWN`. Push that branch and the matching
   `2.7.63.6-citest` tag at **the same commit**. No release starts on this push.
2. In **Actions → RC release orchestrator → Run workflow**, select that branch
   and check **Rehearse a draft with SignPath TEST signing**. The checkbox defaults
   to off; an unchecked manual run stops before any release write. The workflow
   derives the tag from `version.inc` and checks it against the dispatch commit.
   There is no input to select production signing. Leave `SIGNPATH_ENABLED=false`
   while production signing is disabled. See [SignPath setup](../signpath/README.md).
3. This runs the five RC builds, with two SignPath test requests for Windows.
   It requires a **new** draft. Use **Re-run failed jobs** in the original run
   for a failed build or upload. A second dispatch cannot adopt an existing draft.
4. Check **Release / summary**. It requires the five successful publishers, exactly
   seven assets with SHA-256 digests matching their verified manifests, and the
   [test footer](../release-footer-citest.md) with the policy URL for this tag.
   The summary shows the hashes and footer so reviewers can inspect the evidence
   without seeing private draft notes. Missing GitHub digests fail the rehearsal.

The [2.7.63.5-citest rehearsal](https://github.com/supermerill/SuperSlicer/actions/runs/49293572913)
verified all seven SHA-256 digests after retrying macOS ARM without rebuilding
or re-signing Windows.

The draft is marked **TEST ONLY — DO NOT PUBLISH** and flagged as a prerelease.
It contains test-signed Windows files, not trusted release binaries. Keep the run
link, draft, tag and a screenshot until review is complete: the policy URL uses
the tag. Afterwards an administrator with the `Version tags` bypass can remove
the draft first, then its test tag and branch. Never relax the official tag rules.
Only the exact `-citest` suffix enables a rehearsal; other excluded tags do nothing.

## Production trigger and permissions

Before creating an official tag:

1. Check the [SignPath production preconditions](../signpath/README.md#production-preconditions).
2. Verify that the release commit belongs to the protected branch for its series
   (`2.7` → `master_27`, `3.0` → `master_30`), even for a maintenance release
   after the default branch changes. Both deletion and force-push protection
   must be active.
3. In **Settings → Environments → release-signing**, replace the placeholder
   `signing-disabled-no-release` with the exact **Tag** name (no branch, wildcard
   or `refs/tags/` prefix). Require maintainer review for each signing attempt
   and disable administrator bypass.
4. Set `SIGNPATH_ENABLED=true` only when ready. Create and push **that tag alone**:

```bash
git tag 2.7.63.0-beta <commit>
git push origin 2.7.63.0-beta
```

The tag must equal the version of `version.inc` at that commit (`2.7.63.0`,
`2.7.63.0-beta`, `2.7.63.0-rc.1`; no `v` prefix, no `+...`). Preparation refuses, before
any GitHub write: another event, a deleted or force-updated tag, a tag that does not match
`version.inc`, and a tag that does not point at the checked-out commit (annotated tags are
resolved to their commit). Production cannot be started manually. Push one tag per
`git push`: GitHub does not start workflows for a push of more than three tags.

CI **never creates, moves or deletes a tag**. If the tag disappears, preparation stops
before creating the draft: creating a release would recreate the tag implicitly. This
check is a second line of defense, not an atomic guarantee: the tag could still vanish
between the check and the draft creation. **Before the first tag**, protect version tags
in the repository rules so that only maintainers can create them and nobody (including
GitHub Actions) can update or delete them.

**Deploy the workflow definitions to the default branch before the first RC run.**
GitHub can refuse release creation/update with `GITHUB_TOKEN` when the target commit's
`.github/workflows/` files differ from the default branch: that requires the separate
Workflows write permission, which `GITHUB_TOKEN` cannot have. Keep these definitions
synchronized on the default branch and `rc`; do not work around the refusal by moving
a version tag or adding a maintainer PAT. See [GitHub's create-release restrictions](https://docs.github.com/en/rest/releases/releases#create-a-release).

All dependency and application jobs check out the **tagged commit**, never a floating
branch. Local `workflow_call` references resolve to the workflow revision of that tag, so
a re-run uses the definitions of the tag, not later fixes. Only `release_rc.yml` passes
`stage_release` to the build workflows; they never publish anything themselves.

Offline tests run first, in a job without write access. Preparation has
`contents: write` to create the draft. Compilation/signing jobs have read-only repository
access and do not persist checkout credentials. Each platform has its own publisher job
(`publish_windows`, `publish_macos_intel`, ...) that calls `release_upload.yml`, with
`contents: write`, on a fresh hosted runner, after that platform's build only.
It downloads the **exact artifact ID from the same workflow run**. A manifest binds
the filenames, platform, version and source SHA and verifies each file's SHA-256 after
transfer, before posting the raw files to GitHub Releases. The manifest itself is an
internal Actions artifact, not an additional release download.

The final summary also needs `contents: write` because GitHub restricts draft-release
visibility to push-capable tokens, even for GET requests. Its `verify` command only
reads GitHub state and never changes or publishes the release. The same applies
to `windows_authorize`: check the tag, workflow revision and SHA in GitHub before
approving. This job rechecks the private draft after approval, without the
SignPath token. The read-only signer requires approval from the current attempt
and rechecks the tag, branch and absence of a public release before each request.
Review both requests separately in SignPath. Remove the tag authorization after
the recovery window.

The API helper uses only the job's `GH_TOKEN` (`github.token`). It never reads
`githubtoken.ini`, requires no maintainer PAT and never prints authentication headers.

## macOS and Ubuntu dependency caches

The [macOS](../actions/macos-deps/action.yml) and [Ubuntu](../actions/linux-deps/action.yml)
actions cache `deps/build/destdir`. Nightly and RC use the same key for the same
target and toolchain. Debug, Intel/ARM and GTK2/GTK3 have separate keys. The key
includes the OS and architecture, CMake, Xcode and SDK or GCC, and a hash of the
dependency recipes and the corresponding local action. Changing `version.inc` or
application packaging alone does not invalidate it. Keep changes to the dependency
build in `deps/macos.sh` or `deps/linux.sh`.

To populate caches that new tags can read, run the four individual RC workflows
manually on the default branch (`master_27`). Matching keys alone do not share
caches between sibling branches or tags: a cache saved only on a nightly branch
will not help a release tag. On a hit, macOS skips the dependency tools and library build;
its application job requires an exact restore. Ubuntu still installs the system
packages needed to compile the application. For an exceptional rebuild, delete
the relevant cache under **Actions → Caches** or bump `deps-v1` in the local action.

## Required failures and safe resume

- A version tag pointing at another commit makes the build **fail**. Never move or
  recreate that tag automatically. Increment the version when changing source code,
  including release scripts after a tag has already been created.
- An existing **public** release makes the build **fail**, even if some assets are
  missing. This pipeline only creates/completes **drafts**.
- The tag must exist and still point at the tagged commit before every write. A
  missing tag is an error, never an invitation to recreate it.
- Each draft records, in its managed footer, the commit it was created for. A draft
  left over from a deleted tag that pointed at another commit is refused before any
  build or upload: delete that draft first, so that a draft never mixes files of two
  commits. A draft created before this record existed is adopted only while it has no
  release files. Edit release notes only outside the managed footer block.
- A production retry skips builds with a unique, unexpired `release-<platform>-<attempt>`
  artifact in the original run. The publisher downloads that ID, validates its
  manifest and checks the size and SHA-256 of every existing companion before
  adding a missing file. The summary requires all five publishers, seven matching
  GitHub digests and the exact managed footer. Existing files are never replaced.
- An empty/incomplete GitHub upload (`starter`, zero bytes, etc.) is an explicit
  error. Inspect/remove only that failed upload manually before retrying. The helper
  does not delete remote assets on your behalf.
- If one platform fails, the others continue and can populate the draft. The final
  summary lists complete/missing files and platform results and fails if files remain
  missing. A complete release is **still a draft**, never published automatically.

For production, use the **original run**:

| Failure | Retry |
| --- | --- |
| Build or initial signing configuration check | **Re-run all jobs** to refresh the draft inventory before recompiling any missing target |
| Approval or signing, no staged Windows release artifact | Re-run **Windows / approve production signing** for a fresh approval within the seven-day lifetime of the unsigned input |
| Upload or summary | **Re-run failed jobs**; for a missing ZIP or MSI, re-run **Windows / publish to draft** only |

A full retry can recover a partial Windows pair without compilation or signing:
the publisher must match the existing companion against the original artifact.
If a staged artifact has **no** corresponding draft file, retry its original
publisher first, using the ID from the build job. A name alone is not proof of
origin. If the original artifact is missing, expired, ambiguous or divergent,
stop, preserve the draft and inspect the original run and signing requests.
If recovery is impossible, use a new version and tag rather than mixing builds.

The master's concurrency group serializes runs of the same tag and does not cancel a
running release; different tags do not wait for each other. GitHub can replace an older *pending* run with a newer pending run. Ref and
draft state are checked again before each publication. GitHub does not offer an
atomic "upload only while draft" operation: **do not publish the draft manually
until the workflow has finished**. Never publish it while jobs are still uploading.

## Signing and notes

For official tags, `Release / prepare` requires `SIGNPATH_ENABLED=true` and the
exact policy slugs `release-signing` and `test-signing`. If any of these checks
fail, it stops **before creating a draft or starting any platform build**.
Platform builds and uploads run independently after preparation succeeds.

The Windows packaging worker requires a valid production certificate for signing
and accepts production requests only from `release_rc.yml` on a tag push.
Only manual `-citest` rehearsals and opted-in manual nightlies use the self-signed
test certificate; see [SignPath setup](../signpath/README.md).

The production footer is read from [`.github/release-footer.md`](../release-footer.md) at the
release commit. `{{CODE_SIGNING_POLICY_URL}}` becomes a link to the policy at that tag.
The helper owns only its delimited footer block: handwritten release notes before
and after it are preserved across retries. You still write the release notes and
publish the release manually.

After a **stable** release is publicly published, the separate
[`release_winget.yml`](../workflows/release_winget.yml) can submit its Windows MSI to
WinGet. It is disabled until the first package is accepted and `WINGET_ENABLED=true`;
see the [WinGet setup and manual first submission](../winget/README.md). Drafts,
beta releases and nightly builds are not submitted. The RC master never receives
the external WinGet token.

The separate [`release_chocolatey.yml`](../workflows/release_chocolatey.yml) can submit
the same public stable MSI to Chocolatey after `CHOCO_ENABLED=true`. It requires
publishing rights for the existing `superslicer` package and an agreed/tested transition
from its portable ZIP package; see [Chocolatey setup](../chocolatey/README.md). The RC
master never receives `CHOCO_API_KEY`, and a push does not bypass community moderation.

## Offline verification and migration

```powershell
python -B -m unittest discover -s .github/scripts/tests -v
```

Tests use a fake API: no credentials, real refs/releases, upload or remote builds.
Install PyYAML to include the workflow-structure tests; core release tests use only
the standard library. Also run `actionlint` on the master, `ci_rc.yml`, the publisher and the workers,
plus the local SignPath/runtime packaging smoke tests where their Windows prerequisites
are installed. These do not replace five real platform builds or a production-signing
integration test. The master runs the offline tests, with PyYAML, before its first
GitHub write.

`create_release.py` is now a **legacy manual recovery tool**, not part of the release
pipeline. Do not use it to assemble the new RC drafts: it selects Actions artifacts
by branch/date rather than exact commit. Its token logging is removed, but it still
uses a local PAT if explicitly invoked. No old release/tag or local release folder
is migrated, overwritten or deleted automatically. `create_releasemacos.py` is left
untouched.
