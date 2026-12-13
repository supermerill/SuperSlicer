## Code signing policy

**TEST ONLY — DO NOT PUBLISH.** This draft uses a self-signed SignPath test certificate, not a trusted production certificate.

For production releases: Free code signing provided by [SignPath.io](https://about.signpath.io), certificate by [SignPath Foundation](https://signpath.org).

The Windows installer and SuperSlicer's own executables and DLLs are
signed with the test certificate. The portable ZIP contains the same
test-signed binaries.

Third-party libraries retain their original signatures, if any.

See the [code signing policy]({{CODE_SIGNING_POLICY_URL}}) for team roles, signing scope and privacy information.
