# Field corpus

Real recordings that every build must replay as expected: one directory per
case, each a field tape trimmed to the frames that show one problem, with
`case.json` (why it is here, what the replay must show) and `baseline.json`
(what this engine sees in those frames). See docs/field-tape.md → Corpus.

The engine tests replay every case (`field_corpus_replays_as_expected`), so a
case fails CI when the engine stops seeing what it should, or sees something
else than its baseline. A case holds at most 8 MB: keep it to the few frames
that matter (`tape trim --every K`).
