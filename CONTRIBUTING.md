# Contributing

```
git clone https://github.com/redsid5/swing && cd swing
pip install -e ".[dev]"
ruff check src tests examples && ruff format --check src tests examples && mypy && pytest
```

The tests take under a minute, because simulated time doesn't wait.

**Good first contributions:** a driver for a robot you own, or a job you know well.

A change is ready when:

- it has a test that fails without it
- it doesn't let the planner, or your parts, get past the guard
- the README's status table is still true. "Implemented" means someone ran it
- it adds no dependency to the core

A new driver should say what it was tested on, and pass a full mission with a lost position and a person taking over.
