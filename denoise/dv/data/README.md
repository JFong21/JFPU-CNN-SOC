# Test stimulus

`speech_sc_test.wav`: 1.2 s, 16 kHz, 16-bit mono. Three words from one speaker in the **test**
split of Google Speech Commands v0.02 (Warden, P., "Speech Commands: A Dataset for
Limited-Vocabulary Speech Recognition", arXiv:1804.03209, 2018), strung together by
`ml/dn_prep.py` (pauses added, level normalised) and resampled to 16 kHz. License: CC BY 4.0
(https://creativecommons.org/licenses/by/4.0/). Used by `dv/test_dn.py` so the network's gains
cover their whole range in the bit-exact tests. No noise from ESC-50 (CC BY-NC) is committed.
