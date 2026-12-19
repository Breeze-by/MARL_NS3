"""Per-run DDS trust roots. Only the domain identity and public files leave setup."""
import os
from pathlib import Path
import shutil
import sys
from unittest.mock import patch


ROOT = Path('/tmp/tb-security')
DOMAINS = (91, 92, 93, 94, 95)


def security_env(root, domain):
    number = int(domain)
    if number not in DOMAINS:
        raise ValueError(f'No Waffle DDS identity for domain {number}')
    return dict(ROS_DOMAIN_ID=str(number), ROS_SECURITY_ENABLE='true',
                ROS_SECURITY_STRATEGY='Enforce',
                ROS_SECURITY_KEYSTORE=str(Path(root)/str(number)),
                ROS_SECURITY_ENCLAVE_OVERRIDE=f'/domain_{number}')


def domain_security(domain):
    """Select credentials for one context during serial startup, before spinning."""
    return patch.dict(os.environ, security_env(ROOT, domain))


def create(root):
    from sros2.keystore import create_enclave, create_keystore

    root = Path(root)
    root.mkdir(mode=0o700, parents=True, exist_ok=True)
    old_mask = os.umask(0o077)
    try:
        for domain in DOMAINS:
            env = security_env(root, domain)
            store = Path(env['ROS_SECURITY_KEYSTORE'])
            store.mkdir()  # Never reuse or overwrite an existing identity.
            # SROS2 pins both signed governance and permissions to ROS_DOMAIN_ID.
            with patch.dict(os.environ, ROS_DOMAIN_ID=env['ROS_DOMAIN_ID']):
                create_keystore(store)
                create_enclave(store, env['ROS_SECURITY_ENCLAVE_OVERRIDE'])
            shutil.rmtree(store/'private')
    finally:
        os.umask(old_mask)


if __name__ == '__main__':
    create(sys.argv[1])
