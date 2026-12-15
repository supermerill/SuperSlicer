# Windows code signing (SignPath)

**Production signing is disabled.** The GitHub `release-signing` environment
has been inspected but has not yet been used for production signing.

The [manual nightly](https://github.com/supermerill/SuperSlicer/actions/runs/44838255838)
and [2.7.63.5-citest rehearsal](https://github.com/supermerill/SuperSlicer/actions/runs/49293572913)
both passed with the self-signed test certificate. Test signatures do not
establish the publisher's identity. **Never publish test builds.**

| Build | Signing behavior |
| --- | --- |
| Automatic nightly or manual nightly with `sign` unchecked | Unsigned |
| Manual Windows nightly (`ccpp_win.yml`) with `sign` checked | Two test signing requests |
| Push of a `*-test*` or `*-citest*` tag | No release starts |
| Manual [RC rehearsal](../release/README.md#rehearse-a-release-with-the-test-certificate) with `test_signing` checked | Requires a matching `n.n.n.n-citest` tag at the selected commit. Two test signing requests and a test-only draft |
| Push of an official version tag | Preparation stops if production signing is disabled. Otherwise, [production controls](../release/README.md#production-trigger-and-permissions) apply |
| Standalone RC and debug builds | Unsigned |

[`windows_build.yml`](../workflows/windows_build.yml) compiles the commit without
the SignPath secret. [`windows_package.yml`](../workflows/windows_package.yml)
handles signing and packaging in a separate job. Signing failures never fall
back to unsigned packages.

## GitHub settings

Under **Settings → Secrets and variables → Actions**, configure these repository settings:

| Kind | Name | Value |
| --- | --- | --- |
| Secret | `SIGNPATH_API_TOKEN` | API token of the SignPath `CI builds` technical user |
| Variable | `SIGNPATH_ENABLED` | `true` for official releases only. Leave `false` or unset until production is ready |
| Variable | `SIGNPATH_ORGANIZATION_ID` | UUID of the SignPath OSS organization |
| Variable | `SIGNPATH_PROJECT_SLUG` | `SuperSlicer` (exact case; the workflow fallback is `superslicer`) |
| Variable | `SIGNPATH_SIGNING_POLICY_SLUG` | Must be `release-signing` |
| Variable | `SIGNPATH_TEST_SIGNING_POLICY_SLUG` | Must be `test-signing` |
| Variable | `SIGNPATH_TEST_CERTIFICATE_THUMBPRINT` | Required for tests: 40 hexadecimal digits, the SHA-1 thumbprint of the self-signed certificate |

The `CI builds` user can submit to both policies but cannot approve requests.
The `release-signing` GitHub environment protects the official workflow path,
**not access to the shared repository secret**. Other workflows with access to
that secret could submit production requests. Require trusted builds, repository
origin verification and manual approval in SignPath. Disable **Allow self-approval**.

## SignPath OSS configuration

Connect the `SuperSlicer` project to `supermerill/SuperSlicer` and link the
**GitHub.com** trusted build system. Limit the [SignPath GitHub App](https://github.com/apps/signpath)
to this repository. Assign `CI builds` as Submitter on both policies:

- `test-signing`: use the self-signed test certificate. Update the GitHub
  thumbprint when replacing it.
- `release-signing`: use the Foundation production certificate and require
  manual maintainer approval for each request.

## Production preconditions

Before enabling production signing:

1. Complete a [test-signed RC rehearsal](../release/README.md#rehearse-a-release-with-the-test-certificate).
2. Verify MFA on both GitHub and SignPath for all team members.
3. Check the [code signing policy](../../doc/Code%20signing%20policy.md) links,
   team roles and privacy statements. Complete the SignPath Foundation review
   and confirm the production certificate is assigned to `release-signing`.
4. Follow the [release guide](../release/README.md#production-trigger-and-permissions)
   to authorize the exact tag in GitHub before pushing it.

After the push, review the workflow, tag and commit SHA before approving the
GitHub environment for the attempt that performs signing. In SignPath, check
the repository, workflow, tag, commit SHA and file list before approving **each**
request (binaries, then MSI). Publish the draft manually only after the workflow
succeeds.

## Signing scope and verification

Build, both signing requests and packaging must stay in the same workflow run.
The SignPath GitHub Action looks up artifact IDs in the requesting run.
Use these two custom artifact configurations:

1. **[`windows-binaries`](artifact-configuration-binaries.xml)**.
   `Prepare-Binaries.ps1` stages only the five project EXE/DLL files listed in
   the XML. Both the script and SignPath check the `SuperSlicer` product name
   and common product version. The action submits the staged files. CI verifies
   all five signatures before copying the files into `build/package/`.
   Never submit the entire package or all DLLs from the build directory:
   they include [third-party libraries](../windows/README.md).
2. **[`windows-msi`](artifact-configuration-msi.xml)**.
   WiX builds the installer from the package. The action submits the MSI for
   a separate signature. The XML matches `SuperSlicer_*.msi` by path. CI checks
   the signed installer's numeric version and compares its EXE and DLL files
   against the package. For releases, CI also checks the portable ZIP against
   the package. The ZIP itself is unsigned.

Test verification checks the pinned certificate, its validity and code-signing
usage. `WinVerifyTrust` must verify the signature and file digest; only the
expected untrusted-root error is tolerated. No trust store is modified.
Production uses `signtool verify /pa /all` without exceptions for both the
binaries and the MSI.

Test ZIP and MSI build artifacts use `test-signed_nightly_...` or
`test-signed_rc_...`. Rehearsal draft filenames include `-citest`.

Re-running the signing job can submit new requests and requires fresh approval
when the policy mandates it. Re-running a publisher does not re-sign. For a
partial Windows upload, [retry only the original publisher](../release/README.md#required-failures-and-safe-resume).

## Local verification

On Windows with Visual Studio 2022, CMake, the Windows SDK and WiX v3:

```powershell
./.github/signpath/tests/Test-Integration.ps1 -WorkDirectory <new-test-directory> -WixDirectory <wix-v3-bin-directory>
```

The test checks the allowlist, metadata, certificate pinning, missing,
unexpected or tampered outputs, MSI signatures and public-root verification.
It creates and deletes a temporary test certificate in the current user's
certificate store without changing root trust or contacting SignPath.

References: [GitHub integration](https://docs.signpath.io/trusted-build-systems/github),
[artifact configuration](https://docs.signpath.io/artifact-configuration),
[OSS requirements](https://signpath.org/terms).
