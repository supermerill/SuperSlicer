# Windows code signing (SignPath)

Release signing is requested by the [RC release orchestrator](../release/README.md)
`release_rc.yml` for a pushed version tag (`Release` binaries) and performed by the
packaging worker `windows_package.yml`, after `windows_build.yml` has compiled the commit
in a separate job without any SignPath secret. Production signing requires a version
tag push. Test signing requires an explicit manual nightly or a
[manual RC rehearsal](../release/README.md#rehearse-a-release-with-the-test-certificate).
`.github/workflows/ccpp_win.yml` (`RelWithDebInfo`) supports **manual test signing only**,
through the same two workers.
`ccpp_win_debug.yml` is not integrated. Signing is **off by default**.

| Build | Signing behavior |
| --- | --- |
| Ordinary nightly push (including `debug_win`) | Never submits a signing request |
| Manually dispatched nightly, `sign` unchecked | Ordinary unsigned build |
| Manually dispatched nightly, `sign` checked | Uses the pinned self-signed certificate and test policy; two requests |
| Push of an `n.n.n.n-citest` tag | No build or signing request |
| Manual RC orchestrator, `test_signing` checked | Requires the matching `-citest` tag on the selected commit. Uses the same test policy and pinned certificate as the manual nightly; two requests and a test-only draft |
| Push of any other version tag | `release_rc.yml` builds Windows when its release files are missing; requires production signing. Before compiling it checks only the public variables; the token and the signature are checked by the packaging job. Otherwise it fails and publishes nothing for Windows |
| Push to `rc`, `debug_win`, manual Windows RC | Never signs (`ci_rc.yml`, `ccpp_win_rc.yml`) |

**Before setting `SIGNPATH_ENABLED=true`**, separate the tokens: the shared repository
secret can be read by any workflow of the repository, whatever the caller check of the
packaging worker. Put the production token in a `release-signing` environment restricted
to production tags with required approval. Keep the existing test token limited to
the test policy for both manual workflows. Keep SignPath's own approval on the production policy.

## GitHub settings

In the repository, open **Settings → Secrets and variables → Actions**.
Add the following repository **variables** (not secrets):

| Variable | Value |
| --- | --- |
| `SIGNPATH_ENABLED` | enables **RC production** signing only; leave unset/`false` until the production certificate is ready. Does not enable nightly signing |
| `SIGNPATH_ORGANIZATION_ID` | UUID of the organization actually containing the project and certificate |
| `SIGNPATH_PROJECT_SLUG` | `superslicer` by default; override if the existing project has another slug |
| `SIGNPATH_SIGNING_POLICY_SLUG` | RC **production** policy slug, e.g. `release-signing` |
| `SIGNPATH_TEST_SIGNING_POLICY_SLUG` | **test** policy for manual nightlies and RC rehearsals, e.g. `test-signing`; must differ from the production policy |
| `SIGNPATH_TEST_CERTIFICATE_THUMBPRINT` | **test only**, mandatory: SHA-1 thumbprint (40 hex characters) of the self-signed certificate, copied from SignPath or its exported public certificate |

Use the existing `SIGNPATH_API_TOKEN` repository **secret** for both test workflows.
Its CI user needs **submitter** permission on the test policy only. The current
release workflow still references this secret; isolate the production credential
in the workflow and environment before enabling production. Missing
required settings fail early when signing is enabled; signing failures never silently
fall back to publishing unsigned binaries.

## Objects to create in SignPath

In the selected organization, create or check these objects. Slugs must match CI exactly.

| Object | Slug used by CI | Notes |
| --- | --- | --- |
| Organization | — | its UUID goes in the `SIGNPATH_ORGANIZATION_ID` GitHub variable |
| Trusted Build System | — | add *GitHub.com*, then link it to the project. SignPath then checks that the artifact really comes from a GitHub workflow |
| Project | `superslicer` | Settings → connect the GitHub repository |
| Test Signing Policy | e.g. `test-signing` | assign the self-signed test certificate and put the slug in `SIGNPATH_TEST_SIGNING_POLICY_SLUG` |
| Production Signing Policy | e.g. `release-signing` | assign the production certificate and put the slug in `SIGNPATH_SIGNING_POLICY_SLUG`; authorize the submitter and require maintainer approval |
| Artifact Configuration | `windows-binaries` | content of `artifact-configuration-binaries.xml` |
| Artifact Configuration | `windows-msi` | content of `artifact-configuration-msi.xml` |
| API token | — | token of the project's CI user, stored as the `SIGNPATH_API_TOKEN` GitHub secret |

For OSS trusted-build verification, use the existing **CI builds** technical user as
Submitter. Do not substitute an interactive administrator's personal token. A personal
account can remain an Approver; a CI user does not need a dashboard login or email
confirmation to authenticate with its token.

Use MFA for both GitHub and SignPath accounts. Restrict the project's allowed source
repository/branches to the intended SuperSlicer builds. When requested by SignPath's
integration or policy checks, install the [SignPath GitHub App](https://github.com/apps/signpath)
with access limited to this repository.

Artifact configurations are created with **Add → Custom** and the XML pasted in.
**Upload an artifact sample** instead only if the XML drifts from the real package:
it regenerates the file list from an actual ZIP and is the fastest way to see what
SignPath recognised.

## Certificate

A self-signed test certificate is enough to validate the pipeline, but Windows runners
do **not** trust it by default. Set `SIGNPATH_TEST_CERTIFICATE_THUMBPRINT` to pin this
exact certificate. Test verification checks the certificate's validity and code-signing
usage and calls Windows `WinVerifyTrust` to verify each signature and file digest. Only
the expected untrusted-root error is tolerated for this pinned self-signed certificate;
no certificate is installed in a trust store. It rejects missing files, unexpected
files, unsigned or tampered files and signatures made with another test certificate.
The MSI is verified too. Production uses `signtool verify /pa /all` without exceptions.

The portable and MSI test artifacts use `test-signed_nightly_...` or `test-signed_rc_...`.
Rehearsal draft files include `-citest` in their names. **Never publish test builds.**
Self-signed test signatures do not remove Windows publisher warnings.
Only ask SignPath OSS support for the production certificate after a complete manually
dispatched nightly test. Ordinary nightly runs ignore the signing configuration entirely.

If the project is invalid, read its validation details and check the policy's
certificate, permissions and artifact configuration. For an expired OSS test
certificate, ask OSS support to replace it if you cannot do so in that organization.
Update the pinned thumbprint after replacing a test certificate.

## Switching from the trial organization to the OSS organization

Keep signing disabled while switching. The old trial organization's objects and
certificate do not automatically move to the OSS organization:

1. Accept the invitation and select the **OSS** organization.
2. Check/create the project, GitHub trusted build system link, signing policy,
   submitter/approver permissions and both artifact configurations there.
3. Change `SIGNPATH_ORGANIZATION_ID`, policy/project slugs if different, the
   `SIGNPATH_API_TOKEN` secret and the test certificate thumbprint in GitHub.
4. Manually dispatch the nightly workflow with `sign` checked and complete an end-to-end
   test in the OSS organization. Keep RC production signing disabled during this test.

Once SignPath has reviewed the setup and imported a **production** certificate, assign
it to a manually approved release policy and set `SIGNPATH_SIGNING_POLICY_SLUG`. Enable
`SIGNPATH_ENABLED=true` only after isolating production credentials as described above.
Production uses normal Windows trust. Manual nightlies and `-citest` rehearsals use
the test policy and certificate thumbprint.

## Why the artifact is not the whole package

`build/package/` contains the required VC runtime DLLs and Mesa, which are not ours to
sign. Moreover, `src/Release/` and `src/RelWithDebInfo/` also contain copied `libgmp-10.dll` and
`libmpfr-4.dll`, so **copying `*.dll` from there is unsafe too**.

`Prepare-Binaries.ps1` uses the XML's explicit five-file allowlist, validates their
`ProductName` and common `ProductVersion`, and submits only those files. All five
carry VERSIONINFO resources (including the two DLLs); the viewer keeps its distinct
file description but uses the same product name. The actual product version is passed
as the required `version` parameter and enforced by SignPath on all five files.

The verified signed result is copied into `build/package/` before the MSI is harvested.

The MSI is signed in a second request, after `light.exe`. See the
[DLL packaging notes](../windows/README.md) for actual runtime dependencies and Mesa.

## First run

`wait-for-completion: true` means CI waits for the signing request to be approved.
If the signing policy requires manual approval, open SignPath → *Browse* and approve
while the workflow is running. If it times out, raise
`wait-for-completion-timeout-in-seconds` in the workflow.

There are **two signing requests per build**: binaries, then MSI. Both need approval
when manual approval is configured. Check trial quotas before testing: a trial plan
may not allow both requests; use the OSS organization's test certificate for integration.

The manual Run workflow button requires the workflow on GitHub's default branch.
Push these changes to the branch being built before trying the integration.

Ordinary nightly runs can be repeated without any signing credentials or SignPath quota.
Input artifacts include `github.run_attempt` in their names and final artifacts use
`overwrite: true`, so GitHub job re-runs do not conflict with immutable artifact names
left by an earlier attempt. **Re-running an explicitly signed build submits new signing
requests**, consumes quota again and still requires approval. SignPath pipeline policies
may disallow re-runs (or cap supported attempts); use a fresh workflow run if required.

For RC draft publication, an already complete Windows platform is skipped before
building or submitting a signing request. A partial draft may rebuild Windows and
submit both signing requests again, but keeps existing release assets unchanged.
The orchestrator always keeps the tag's original SHA and never modifies a public release.

Before requesting the production review, link the [code signing policy](../../doc/Code%20signing%20policy.md)
from the actual project home/download/release pages as well, and confirm the listed
team roles and privacy statements accurately describe the project.

References: [GitHub integration](https://docs.signpath.io/trusted-build-systems/github),
[artifact configuration](https://docs.signpath.io/artifact-configuration),
[OSS requirements](https://signpath.org/terms).

## Why test signing builds a new nightly

Run **C/C++ Nightly windows x64** manually with `sign` checked. The build, both
signing requests and packaging must stay in the same workflow run. Re-running an
unsigned push does not change its signing mode.

In the [December 2026 probe](https://github.com/supermerill/SuperSlicer/actions/runs/49010529164),
GitHub downloaded and checked the five unexpired binaries from the
[source nightly](https://github.com/supermerill/SuperSlicer/actions/runs/47550746708).
The SignPath v3 connector looked up their artifact ID in the requesting run instead
and rejected it (HTTP 400). Re-uploading them would attribute them to a different
run, so we keep the manual build and sign its own artifacts.

## Local verification

On Windows with Visual Studio 2022, CMake, the Windows SDK and WiX v3 installed:

```powershell
./.github/signpath/tests/Test-Integration.ps1 -WorkDirectory <new-test-directory> -WixDirectory <wix-v3-bin-directory>
```

This builds tiny EXE/DLL fixtures using the actual resource templates and checks the
allowlist, metadata, certificate pinning, missing/unexpected outputs, tampering,
absence of changes to root trust and MSI verification using the actual installer template.
It also checks normal public-root verification on the Microsoft-signed SDK tool.
It creates and deletes its own temporary test certificate in the current user's
certificate store. It does not contact SignPath,
install an MSI, or replace an end-to-end CI test with the real SignPath organization.
