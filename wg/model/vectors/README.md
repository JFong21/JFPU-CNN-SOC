# Test vectors

Published test vectors for the crypto in the WireGuard build, copied unchanged from the
`cryptography_vectors` 51.0.1 package (PyPI, Apache-2.0 OR BSD-3-Clause), which reformats them
from their sources into one `KEY = value` layout:

| file | source |
|---|---|
| `chacha20_rfc7539.txt` | RFC 7539 (= RFC 8439) Appendix A.2, ChaCha20 encryption |
| `poly1305_rfc7539.txt` | RFC 7539 (= RFC 8439) Appendix A.3, Poly1305 |
| `aead_boringssl.txt` | RFC 7539 2.8.2 (the "sunscreen" AEAD) and BoringSSL's ChaCha20-Poly1305 vectors: empty, short, long, every padding case |
| `aead_openssl.txt` | OpenSSL's ChaCha20-Poly1305 vectors, including wrong tags that must fail |
| `x25519_rfc7748.txt` | RFC 7748 5.2, X25519 |
| `blake2s.txt` | BLAKE2s-256 of short messages |

RFC 8439 sections 2.3.2, 2.4.2, 2.5.2, 2.6.2 and RFC 7748 6.1 (the Alice/Bob key exchange) and 5.2
(1 and 1,000 iterations) are short enough to be written straight into `wg/model/test_vectors.py`;
that file also checks each one against the `cryptography` library, so a typo in a copied vector
would show up as a mismatch there.
