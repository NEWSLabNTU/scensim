# 264: a rosdep pip key breaks the system pytest

**Status:** fixed in code and tests (118, 2026-12-03; red 010d52f9 and 0f3f4cee). **Severity:** medium: on any host that rosdep-installs
scensim, every pytest run that loads plugins fails before collecting a test; the lab hosts were
spared only because none had run that install. **Found:** 2026-12-03, by 118, in the queue lane
of the PR workflow's CI (rollout step 2, run 46967349677), whose image installs the workspace's
rosdep keys.

## What happened

```
FAILED scripts/test_user_site_rule.py::test_the_lanes_with_the_user_site_import_no_scipy_or_torch
  File "/usr/local/lib/python3.10/dist-packages/anyio/pytest_plugin.py", line 14, in <module>
    from _pytest.scope import Scope
ModuleNotFoundError: No module named '_pytest.scope'
```

`scensim`'s package.xml declares `<exec_depend>python3-huggingface-hub-pip</exec_depend>` (since
bdb0177e, 082 step 4). rosdep resolves a `-pip` key with `pip install`, unpinned, into the system
Python (`/usr/local/lib/python3.10/dist-packages`). huggingface_hub 2.5 requires httpx2, which
requires anyio 4.16, and anyio registers a pytest plugin (the `pytest11` entry point) that imports
`_pytest.scope`, which pytest gained in 7.0. Jammy's pytest is 6.2.5 (`python3-pytest`, the
workspace's test_depend), so every pytest that autoloads plugins dies at start-up. `just test`'s
lanes mostly set `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` and pass; the user-site rule's probe runs a
lane as it runs on a host, plugins on, and failed.

The dependency is optional by design: the same package.xml says `assets fetch` uses
huggingface_hub "when importable; without it the Hub is reached over plain HTTPS with the
standard library" (docs/design/projects-and-pilots.md).

## The fix

1. Drop the `python3-huggingface-hub-pip` exec_depend from `scensim`; keep the comment saying
   the hub client is optional and how `assets fetch` works without it.
2. `scripts/check_package_xml.py` refuses any dependency on a rosdep `-pip` key, naming the
   package, the key and this issue: rosdep installs such a key unpinned, into the system Python
   the apt stack runs on, where any new release can break it. A Python dependency is an apt key,
   or optional.
3. The CI image (`.github/ci/Dockerfile`, ci-pr-lane) skips the key until this lands and runs a
   one-test pytest with plugins autoloaded, so a plugin a later install brings fails the image
   build.

Red first: `scripts/test_check_package_xml.py`, a pip key refused with the package, the key and
264 named; every dependency type counted; apt keys and workspace packages passing; the
workspace having none.

## Built (118, 2026-12-03)

`check_package_xml.py` takes `--root` and `--no-colcon` (for its tests) and refuses a `-pip` key
in any dependency type, naming the package, the key and this issue. scensim's package.xml no
longer depends on `python3-huggingface-hub-pip`; its comment says why. No other package.xml
under src/ names a pip key.

## The user site (133's call, 2026-12-03)

The same anyio reached the user site by another road: `just setup` ran `pip install --user
huggingface_hub yamale`. Hosts that ran it keep anyio in ~/.local whatever setup does now, so:

1. Every lane `just test` keeps with the user site turns pytest's plugin autoload off
   (`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`); scensim_launch's was the one that did not. A plugin a
   lane needs it would load by name (`-p <module>`); scensim_launch's tests use none: 434
   passed, 2 skipped, 1 failed with plugins on and off alike (gate-c5c's install; the failure
   is that tree's acb overlay ordering). `test_user_site_rule` checks it statically; its probe
   already runs each lane with the variables the lane sets (issue 260's fix).
2. `just setup` no longer installs huggingface_hub (nor brotli, which only the hub needs); it
   says that `scensim assets fetch` downloads over plain HTTPS without it, and how to add it.
   `test_check_package_xml` checks that no pip install in the justfile names it.

On a full checkout `check_package_xml` also met SSv2's `python3-yamale-pip`
(`scenario_test_runner`, our fork's): the one exception, by package and key (`ALLOWED_PIP`);
yamale is pure Python with no pytest plugin. The texts that spoke of rosdep's pip keys
(`scripts/release/check_links.sh`, the PyPI front end's rosdep comment, roadmap 089, the
install guide) now say what is left.
