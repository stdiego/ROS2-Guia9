from setuptools import setup

package_name = 'an5_mover_path'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name, package_name + '.cinematica_usuario'],
    package_data={package_name + '.cinematica_usuario': ['ORIGEN.md']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='Curso AN5 - Universidad del Cauca',
    maintainer_email='curso.an5@example.org',
    description='Guía 07: cuadrado con orientación variable, evaluación de cinemática y prueba segura',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'verificar_cinematica = an5_mover_path.verificar_cinematica:main',
            'ir_a_home = an5_mover_path.ir_a_home:main',
            'cuadrado_articular = an5_mover_path.cuadrado_articular:main',
            'cuadrado_cartesiano = an5_mover_path.cuadrado_cartesiano:main',
            'circulo_articular = an5_mover_path.circulo_articular:main',
            'capturar_ruta = an5_mover_path.capturar_ruta:main',
            'procesar_ruta = an5_mover_path.procesar_ruta:main',
            'reproducir_ruta = an5_mover_path.reproducir_ruta:main',
        ],
    },
)
