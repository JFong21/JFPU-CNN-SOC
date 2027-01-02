# Talking keyboard: measured results

Produced by `python3 tts/model/evaluate.py` (186 s). Every synthesized sample comes from `tts_model.py`, the model the RTL matches sample for sample (tts/dv). Nothing here was run on the board.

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

## 2. Intelligibility (Whisper tiny.en listening, vs eSpeak NG)

Recognizer: Whisper tiny.en (int8 ONNX, sherpa-onnx), which neither system was tuned against except for the speed/lengthening choices made on 30 other sentences. eSpeak: `eSpeak NG text-to-speech: 1.51`, voice en-us, default speed, 22,050 Hz. Ours: default switches (speed 8, pitch 125 Hz), 16,276 Hz.

| test | items | ours | eSpeak NG |
|---|---|---|---|
| word error rate, 100 sentences (926 words) from Alice and Sense and Sensibility | 100 | **54.6 %** | **36.0 %** |
| isolated words of the CMUdict test split, not in the dictionary, word wrong | 100 | 97.0 % | 91.0 % |

The isolated words are spoken by the shipped system, whose tree was trained on all of CMUdict, test split included: they are not new words to it (section 1's held-out table is). eSpeak may have them in its own dictionary too. Whisper fails most isolated rare words from either voice.

**The gap:** on sentences the recognizer gets 54.6 % of our words wrong against 36.0 % of eSpeak's, 18.7 points worse (1.52x the errors). eSpeak has a hand-written rule set of thousands of rules plus a large dictionary, and a tuned Klatt-style voice; this design has a 40k-node tree, 2048 exceptions, one segment table and simple prosody, in 100 % RTL. A small recognizer is also harsh on any synthetic voice; both numbers would be lower with a larger model or human listeners, and no human listening test was done.

### Sentences (first 25)

| text | heard (ours) | heard (eSpeak) |
|---|---|---|
| 'What else have you got in your pocket?' he went on, turning to Alice. | Well, if I said you got in your pocket, he went on earning a palace. | What else have you got in your pocket? He went on, turning to Alice. |
| At any rate it would be most ungenerous. | At any rate it will be most dangerous. | and that any rate it would be most generous. |
| And she's such a capital one for catching mice you can't think! | And she's such a happy to learn for passion, we see you at the beginning. | And she's such a capital one for catching my you can't think. |
| Palmer, in her way, was equally angry. | All of her, in her late lobby to will add me. | Palmer, in the way, 1 equally angry. |
| Ferrars is a charming woman, and so is your sister. | For all this charming woman and so is your sister. | There are these are charming women and so is your sister. |
| Jennings, nor Sir John, nor even Mrs. | Genence, Nol Sir John, Nol even misses. | or even missing. |
| I only stood at the door, and heard what I could. | I only stood at the door and heard what I could. | I only stood at the door and heard what I could. |
| His setting off in such a hurry seems very like it. | It's a knock in such a very scene very light. | his setting off in such a very seems very like it |
| 'Never mind!' said the King, with an air of great relief. | Never mind, set the head with a narrow of great release. | never mind, said looking, with an error of great relief. |
| Elinor turned involuntarily to Marianne, to see whether it could be unobserved by her. | [speaking in foreign language] | The latter turned in voluntary to Marion to see whether it could be unobserved by her. |
| There seems to me a very decided difference. | There seems to me a very disoriented difference. | There seems to be a very decided difference. |
| So suddenly to be gone! | So suddenly we could be gone | So suddenly it's a big one. |
| how he'll chuckle over this news! | I'll be shut all over this news | How do you chuckle over this news? |
| She has borne it all, with the fortitude of an angel! | She has fallen at all with the fault of her nature. | She has born it all with the fortitude of an angel. |
| This is always the way with him! | This is always the way we did. | This is always the way we're in the end. |
| are my ideas so scanty? | All my ideas, so scanty | Our ideas, those can be. |
| Is your loss such as leaves no opening for consolation? | This is your loss such as leaves go open in for the consolation. | in your last search has leaves no opening for cancellation. |
| 'I'll fetch the executioner myself,' said the King eagerly, and he hurried off. | I'll fetch the executioner myself, said that it need to leave the finger. | I'll fetch the executioner myself, and looking eagerly, and be very tough. |
| Pratt's purposely to see us. | from that is purpose lead to see us. | Brats, purposely to see us. |
| When he was present she had no eyes for any one else. | Let me last reason she had no lies for anyone else. | when he was present she had no eyes for anyone else. |
| Lucy became as necessary to Mrs. | Lucy the A-Moz necessary to miss it. | using the cannot necessary commission. |
| She was answered in the negative. | She was an insert in the letter. | She won and her didn't have a good idea |
| The whole family perceived it, and Mrs. | The old family perceived it and Mrs. | The whole family perceived it and missing. |
| Every circumstance belonging to him was interesting. | every circumstance belonging to him was interesting. | Every circumstance belonging to him, one interesting. |
| For a few moments every one was silent. | Fallin' blue moment, every one while silent | for a few moments, everyone was silent. |

