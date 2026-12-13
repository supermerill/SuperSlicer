# Code signing policy

Free code signing provided by [SignPath.io](https://about.signpath.io), certificate by [SignPath Foundation](https://signpath.org).

**Production signing is not yet enabled.**

The Windows release workflow has been tested with a self-signed
certificate. Test signatures are intended for validation only and
do not establish the publisher's identity.

Automatic nightly builds are unsigned. Earlier releases have not
been retroactively signed through SignPath.

## What we sign

GitHub Actions builds the Windows release from the tagged source on GitHub-hosted
runners. The first SignPath request covers five files: `superslicer.exe`,
`superslicer_console.exe`, `superslicer-gcodeviewer.exe`, `Slic3r.dll` and
`OCCTWrapper.dll`. The [binary signing configuration](../.github/signpath/artifact-configuration-binaries.xml)
requires the product name `SuperSlicer` and the same product version on all five.

The workflow verifies all five signatures before building the Windows
installer. The [MSI installer](../.github/signpath/artifact-configuration-msi.xml)
is then signed and verified separately.

The workflow checks the installer version and verifies that the installer
and portable ZIP contain the same EXE and DLL files, byte for byte.

The ZIP archive itself is not signed. This policy does not cover Linux
or macOS packages.

SuperSlicer does not sign third-party binaries, including the Microsoft
Visual C++ runtime, Mesa, GMP and MPFR. These files retain their original
signatures, if any.

## Roles

- **Author and committer:** [supermerill](https://github.com/supermerill), the
  project maintainer, can commit directly to stable branches.
- **Reviewer:** [supermerill](https://github.com/supermerill) reviews all
  external contributions before merging them, including changes to build
  scripts and release workflows.
- **Approver:** [supermerill](https://github.com/supermerill) checks the source
  commit and workflow before approving the production job in GitHub and each of
  the two production signing requests in SignPath. The `CI builds` account can
  submit requests but cannot approve them. Publication is a separate manual step.

The [release guide](../.github/release/README.md) describes the checks on version
tags, stable branches, draft assets and SHA-256 digests.

## Privacy policy

SuperSlicer processes your models locally. Checking for software or
profile updates does not upload your models or print files.

- **Update checks** can contact GitHub for new releases and query configured
  repositories for printer and print profile updates.
- **Downloads** can contact GitHub, its content delivery services and other
  configured sources for releases, profiles or files you request. The optional
  FreeCAD integration can check for and download FreePySCAD scripts from GitHub.
  These services receive your IP address and the requested URL.
  SuperSlicer's HTTP client also identifies the application and its version.
  See [GitHub's privacy statement](https://docs.github.com/en/site-policy/privacy-policies/github-general-privacy-statement).
- **Printers and print servers:** when you connect to a configured host or send
  a job, SuperSlicer can transmit credentials, print files, filenames and print
  settings to that host. The operator's privacy policy applies to that service,
  as it does to any third-party profile repository you configure.
