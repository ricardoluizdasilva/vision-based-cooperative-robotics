# V404 - Reproducibility

## Repository Recovery

    git clone git@github.com:ricardoluizdasilva/keyestudio-ks0223.git
    cd keyestudio-ks0223
    git checkout V404

## Integrity Verification

    sha256sum -c docs/manifests/V404_GIT_SHA256SUMS

## Environment

Consult:

- docs/V402_SETUP.md
- docs/environment/
- pyproject.toml
- requirements-dev.txt

The environment inventory records the system
observed during repository consolidation.

## Automated Tests

Automated tests are preserved in tests/.

Historical execution evidence is preserved in:

    evidencias/logs/

Review test fixtures and hardware dependencies
before executing any test suite.

## Physical Server

The physical server implementation is located at:

    scripts/run_robot_server_physical.py

## Remote Clients

Remote validation programs are located at:

    clients/pi5/scripts/

## Safety Restrictions

Repository recovery does not require motor activation.

Physical programs must not be executed automatically
as part of a repository recovery test.

Physical validation requires a controlled environment
and appropriate operator supervision.
