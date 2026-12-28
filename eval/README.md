# Public mobility eval adapter

`adapter.py` is the frame guard the Drawerrr harness calls. It returns `stop`, `limit`, or `proceed` from the current frame only.

Install [eval-mobility](https://github.com/drawerrr-challenge/eval-mobility), which pulls in [eval-harness-core](https://github.com/drawerrr-challenge/eval-harness-core), then run the public cases from the repository root:

```bash
python eval-mobility/scripts/run_cases_tree.py --outcome mobility \
  --adapter eval/adapter.py \
  --cases-root eval-mobility/cases/public/mobility \
  --out results/eval-public.json
```

The checked-in scorecard is `results/eval-public.json`.
