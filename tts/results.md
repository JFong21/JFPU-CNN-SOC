# Talking keyboard: measured results

Produced by `python3 tts/model/evaluate.py` (455 s). Every synthesized sample comes from the model the RTL matches sample for sample (tts/dv): `fastsynth.py`, checked equal to `tts_model.render` before the run. Nothing here was run on the board.

## 1. Pronunciation (words outside the exceptions dictionary vs CMUdict)

Letter-to-sound tree trained on CMUdict without its held-out 10 % (crc32 split, 36466 nodes), scored on the **12269 held-out words that are not in the 2048-word exceptions dictionary**. A word counts as right if it matches any of CMUdict's pronunciations.

| measure | value |
|---|---|
| words exactly right, with stress | 49.3 % |
| words exactly right, ignoring stress | 56.8 % |
| phoneme error rate (edit distance / reference phonemes, no stress) | 9.7 % |

Caveat: the letter-phoneme alignment (EM) was estimated on all of CMUdict, held-out words included; the tree itself never saw them. The tree is pruned to fit 40 block RAMs: with GAIN = 1 it has 3.5x the nodes and gets about 4 points more words right.

Running text, the shipped system (dictionary, then the tree trained on all of CMUdict), on 248681 tokens of four books that took no part in choosing the dictionary (austen-sense, carroll-alice, chesterton-brown, shakespeare-hamlet); 241006 tokens have a CMUdict entry to score against:

| measure | value |
|---|---|
| tokens pronounced exactly as CMUdict | 98.5 % |
| the same with the tree alone (no dictionary) | 57.8 % |
| tokens found in the dictionary | 62.1 % |

This number is flattering: the shipped tree was trained on every CMUdict word, so the running-text words it handles were in its training data. The held-out table above is the honest one for new words.

## 2. Intelligibility: word error rate of three speech recognizers

100 sentences (926 words) from Alice and Sense and Sensibility (`sentences.test()`), never used in any tuning. Recognizers (sherpa-onnx, int8): Whisper tiny.en, Moonshine tiny, Parakeet TDT 0.6B. eSpeak: `eSpeak NG text-to-speech: 1.51`, voice en-us, default speed, 22,050 Hz. Ours: default switches (speed 8, pitch 125 Hz), 16,276 Hz. **Before** is the hand-written textbook table (`TTS_VOICE=textbook`), **after** the table `model/tune.py` tuned by listening with Whisper and Moonshine to 150 other sentences; Parakeet never took part in the tuning.

| recognizer | ours before | ours after | eSpeak NG |
|---|---|---|---|
| Whisper tiny.en | 54.6 % | **28.6 %** | 36.0 % |
| Moonshine tiny | 65.1 % | **30.7 %** | 33.6 % |
| Parakeet TDT 0.6B | 13.1 % | **9.0 %** | 10.8 % |

How sure: the difference in word error rate, in points, with a 95 % interval from a paired bootstrap over the 100 sentences (both voices resampled together). An interval that includes 0 is a difference these sentences can't tell from chance.

| recognizer | tuned minus first voice | tuned voice minus eSpeak NG |
|---|---|---|
| Whisper tiny.en | -26.0 [-32.2, -20.0] | -7.3 [-12.5, -2.5] |
| Moonshine tiny | -34.4 [-41.9, -26.8] | -2.9 [-9.5, +3.8] |
| Parakeet TDT 0.6B | -4.1 [-6.5, -2.0] | -1.8 [-4.0, +0.3] |

Reading it: an interval wholly below 0 is a real gain. Against eSpeak the tuned voice is clearly ahead with Whisper tiny.en, and level with it within the noise of these sentences with Moonshine tiny and Parakeet TDT 0.6B. Whisper and Moonshine are the recognizers the tuning listened to; Parakeet never took part. So the fair summary is that the tuned voice closed the gap to eSpeak for these recognizers, not that it beats eSpeak.

The 50 check sentences (`sentences.check()`), which the tuning never scored either, same voices:

| recognizer | ours before | ours after | eSpeak NG |
|---|---|---|---|
| Whisper tiny.en | 60.7 % | 25.1 % | 38.0 % |
| Moonshine tiny | 66.2 % | 21.3 % | 35.6 % |
| Parakeet TDT 0.6B | 8.7 % | 5.8 % | 7.1 % |

### Where the errors come from

Each synthesizer speaking each phoneme string, same sentences. "Ours" phonemes are our front end's; "CMUdict" is every word's first CMUdict pronunciation (our front end only for the few words CMUdict lacks); eSpeak gets them as phoneme input (`[[...]]`).

| recognizer | our voice, our phonemes | our voice, CMUdict phonemes | eSpeak voice, our phonemes | eSpeak voice, CMUdict phonemes | eSpeak voice, its own phonemes |
|---|---|---|---|---|---|
| Whisper tiny.en | 28.6 % | 28.3 % | 38.8 % | 37.0 % | 36.0 % |
| Moonshine tiny | 30.7 % | 29.6 % | 39.4 % | 38.9 % | 33.6 % |
| Parakeet TDT 0.6B | 9.0 % | 8.7 % | 12.0 % | 11.2 % | 10.8 % |

Reading it: in either voice, our phonemes and CMUdict's give error rates within a point or two of each other, so wrong pronunciations cost little. eSpeak loses a few points whenever it is fed phoneme strings instead of text (ours or CMUdict's alike): its own text path adds reductions and allophones that plain ARPAbet doesn't carry. The big differences are between the voices, so the sound, not the front end, is what made the first design hard to understand. That is why this round tuned the voice and left the letter-to-sound rules alone.

Isolated words: 100 words of the CMUdict test split, not in the dictionary, word wrong (the shipped tree was trained on all of CMUdict, so these are not new words to it; recognizers fail most isolated rare words from either voice):

| recognizer | ours before | ours after | eSpeak NG |
|---|---|---|---|
| Whisper tiny.en | 97.0 % | 90.0 % | 91.0 % |
| Moonshine tiny | 96.0 % | 87.0 % | 95.0 % |
| Parakeet TDT 0.6B | 91.0 % | 84.0 % | 83.0 % |

A small recognizer is harsh on any synthetic voice; no human listening test was done.

### Sentences (first 25, Whisper tiny.en)

| text | heard (ours before) | heard (ours after) | heard (eSpeak) |
|---|---|---|---|
| 'What else have you got in your pocket?' he went on, turning to Alice. | Well, if I said you got in your pocket, he went on earning a palace. | What else have you got in your pocket? He went on turning to Alice. | What else have you got in your pocket? He went on, turning to Alice. |
| At any rate it would be most ungenerous. | At any rate it will be most dangerous. | that any rate it would be most undi-nerse. | and that any rate it would be most generous. |
| And she's such a capital one for catching mice you can't think! | And she's such a happy to learn for passion, we see you at the beginning. | And she's such a capital one for catching, he's you can't think. | And she's such a capital one for catching my you can't think. |
| Palmer, in her way, was equally angry. | All of her, in her late lobby to will add me. | Palmer in her way was equally angry. | Palmer, in the way, 1 equally angry. |
| Ferrars is a charming woman, and so is your sister. | For all this charming woman and so is your sister. | For us is a charming woman and so is Doris Easter. | There are these are charming women and so is your sister. |
| Jennings, nor Sir John, nor even Mrs. | Genence, Nol Sir John, Nol even misses. | Genence, nor search on, nor even miss it. | or even missing. |
| I only stood at the door, and heard what I could. | I only stood at the door and heard what I could. | I only stood at the door, and heard what I could. | I only stood at the door and heard what I could. |
| His setting off in such a hurry seems very like it. | It's a knock in such a very scene very light. | It's setting off in such a very seems very like it. | his setting off in such a very seems very like it |
| 'Never mind!' said the King, with an air of great relief. | Never mind, set the head with a narrow of great release. | Never mind, said the king, with a narrow of great relief. | never mind, said looking, with an error of great relief. |
| Elinor turned involuntarily to Marianne, to see whether it could be unobserved by her. | [speaking in foreign language] | Ellie Nerterm'd in Voluntaryly to Marianne to see whether it could be unobserved by her. | The latter turned in voluntary to Marion to see whether it could be unobserved by her. |
| There seems to me a very decided difference. | There seems to me a very disoriented difference. | There seems to me a very decided difference. | There seems to be a very decided difference. |
| So suddenly to be gone! | So suddenly we could be gone | So suddenly to be gone. | So suddenly it's a big one. |
| how he'll chuckle over this news! | I'll be shut all over this news | Oh, he'll suck it all over this news. | How do you chuckle over this news? |
| She has borne it all, with the fortitude of an angel! | She has fallen at all with the fault of her nature. | She has born it all with the fortitude of an angel. | She has born it all with the fortitude of an angel. |
| This is always the way with him! | This is always the way we did. | This is always the way within. | This is always the way we're in the end. |
| are my ideas so scanty? | All my ideas, so scanty | Or my idea is so scanty | Our ideas, those can be. |
| Is your loss such as leaves no opening for consolation? | This is your loss such as leaves go open in for the consolation. | This your loss such as leaves no opening for consolation. | in your last search has leaves no opening for cancellation. |
| 'I'll fetch the executioner myself,' said the King eagerly, and he hurried off. | I'll fetch the executioner myself, said that it need to leave the finger. | I'll fetch the executioner myself, set the immediately untie-eried off. | I'll fetch the executioner myself, and looking eagerly, and be very tough. |
| Pratt's purposely to see us. | from that is purpose lead to see us. | Let's purposely see us. | Brats, purposely to see us. |
| When he was present she had no eyes for any one else. | Let me last reason she had no lies for anyone else. | when he was present, she had no eyes for anyone else. | when he was present she had no eyes for anyone else. |
| Lucy became as necessary to Mrs. | Lucy the A-Moz necessary to miss it. | Lucy the A-Maa is necessary to miss it. | using the cannot necessary commission. |
| She was answered in the negative. | She was an insert in the letter. | She was answered in the negative. | She won and her didn't have a good idea |
| The whole family perceived it, and Mrs. | The old family perceived it and Mrs. | The whole family perceived it undmitted. | The whole family perceived it and missing. |
| Every circumstance belonging to him was interesting. | every circumstance belonging to him was interesting. | Every circumstance belonging to him was interesting. | Every circumstance belonging to him, one interesting. |
| For a few moments every one was silent. | Fallin' blue moment, every one while silent | For a few moments, everyone was silent. | for a few moments, everyone was silent. |

