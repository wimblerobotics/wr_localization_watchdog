# Copyright 2026 Wimble Robotics
# SPDX-License-Identifier: Apache-2.0
"""Install the wr_localization_watchdog package."""

from glob import glob

from setuptools import find_packages, setup

PACKAGE = 'wr_localization_watchdog'

setup(
    name=PACKAGE,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{PACKAGE}']),
        (f'share/{PACKAGE}', ['package.xml']),
        (f'share/{PACKAGE}/config', glob('config/*.yaml')),
        (f'share/{PACKAGE}/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mike Wimble',
    maintainer_email='mike@wimblerobotics.org',
    description='Detects AMCL localization failures and coordinates a bounded recovery.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'localization_watchdog = wr_localization_watchdog.localization_watchdog:main',
        ],
    },
)
