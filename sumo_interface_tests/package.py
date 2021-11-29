"""
Module tests of the module scenario_generator
"""

import subprocess
from sumo_interface_tests.common.marker import *


@unit_test
@functional
def test_licenses():
    allowed_licenses = ["MIT License",
                                 "BSD License",
                                 "Mozilla Public License 2.0 (MPL 2.0)",
                                 "ISC License (ISCL)",
                                 "Python Software Foundation License",
                                 "Apache Software License"]
    allowed_licenses = ";".join(allowed_licenses)
    print(subprocess.run(["pip-licenses", f"--allow-only='{allowed_licenses}'"], check=True))