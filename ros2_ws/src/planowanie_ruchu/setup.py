from setuptools import find_packages, setup

package_name = 'planowanie_ruchu'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jakub',
    maintainer_email='278319@student.pwr.edu.pl',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ], 
    },
    entry_points={
        'console_scripts': [
            'sim=planowanie_ruchu.symulacja:main',
            'sim2=planowanie_ruchu.symulacjav2:main',
            'sim25=planowanie_ruchu.symulacjav25:main',
            'sim3=planowanie_ruchu.symulacjav3:main',
            'sim4=planowanie_ruchu.symulacjanw:main'
        ],
    },
)
