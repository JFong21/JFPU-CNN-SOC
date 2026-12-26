# Where these vectors come from

- `rfc8554_appendix_f.txt`: RFC 8554 (Leighton-Micali Hash-Based Signatures), Appendix F, test
  cases 1 and 2, copied as hex from the RFC text.
- `acvp_lms.json`: NIST ACVP-Server (github.com/usnistgov/ACVP-Server, commit 3adf0837),
  LMS keyGen/sigGen/sigVer prompt + expected results for the SHA-256 M32/N32 types (a subset).
- `acvp_sha256.txt`: the same repository, SHA2-256 AFT vectors (128 of 512).

Produced by US government work (NIST) and the IETF; included unchanged except for selecting
subsets and converting the RFC's layout to one hex string per field.
