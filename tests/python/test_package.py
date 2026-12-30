"""Run all installed-package tests through the existing command-line entry."""

import unittest

from package_cases.array_allocation import ArrayAllocationTests
from package_cases.contracts import BindingContractTests
from package_cases.floating import FloatingMotionTests
from package_cases.identification import IdentificationTests
from package_cases.robot import PackageTests
from package_cases.closed_loop import ClosedLoopTests
from package_cases.values import ValueTypeTests

# Keep these test classes visible to unittest discovery in this module.
__all__ = [
    "ArrayAllocationTests",
    "BindingContractTests",
    "FloatingMotionTests",
    "IdentificationTests",
    "PackageTests",
    "ValueTypeTests",
]

if __name__ == "__main__":
    unittest.main()
