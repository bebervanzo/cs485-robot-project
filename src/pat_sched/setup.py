from setuptools import find_packages, setup

package_name = 'pat_sched'

setup(
    name=pat_sched,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Taylor BeberVanzo',
    maintainer_email='bebervan@sonoma.edu',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        'service = pat_sched.service_member_function:main',
        'client = pat_sched.client_member_function:main',
        ],
    },
)
