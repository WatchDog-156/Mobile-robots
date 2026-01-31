from setuptools import find_packages, setup

package_name = 'trajektoria'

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
            'kwadrat = trajektoria.ruch_po_kwadracie:main',
            'kolo = trajektoria.ruch_po_kole:main',
            'spirala = trajektoria.ruch_po_spirali:main'
        ],
    },
)
