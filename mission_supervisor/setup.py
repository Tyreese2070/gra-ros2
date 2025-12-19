from setuptools import setup

package_name = 'mission_supervisor'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    py_modules=[],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='fsai',
    maintainer_email='fsai@example.com',
    description='Mission supervisor node for FSAI events',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mission_supervisor_node = mission_supervisor.mission_supervisor_node:main',
        ],
    },
)
