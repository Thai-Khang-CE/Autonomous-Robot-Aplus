# Run 02 notes

- Targeted metric tests: exit 0, 16 passed.
- A full-suite attempt using --ignore for test_week10_protocol still returned exit 1 with the same three pandas/NumPy collection errors. The log is preserved as pytest_suite_without_week10.log; the intended exclusion was not effective in that invocation.
- Invocation: python3 -m pytest -q --ignore=ai/tests/test_week10_protocol.py
- No dependencies or environments were changed.
