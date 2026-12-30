import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'k9_system_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages= find_packages(include=[package_name, package_name + '.*']),
    data_files=[
	('share/ament_index/resource_index/packages',['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml") + glob("config/*.txt")),
        (os.path.join("share", package_name, "assets"),
         glob("assets/*.csv") + glob("assets/*.pickle")),
    ],
    install_requires=['setuptools',
                      'ollama',
                      'webrtcvad-wheels',
                      'faster-whisper',
                      'pvporcupine',
                      'pvrecorder',
                      'mediapipe',
                      'icalendar',
                      'recurring-ical-events',
                      'requests',
                      ],
    zip_safe=True,
    maintainer='Richard Hopkins',
    maintainer_email='hopkira@googlemail.com',
    description='System nodes for K9',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'internet_monitor = k9_system_pkg.internet_monitor:main',
            'back_lights = k9_system_pkg.back_lights:main',
            'ears = k9_system_pkg.ears:main',
            'eyes_tail = k9_system_pkg.eyes_tail_node:main',
            'k9_client = k9_system_pkg.k9_client:main',
            'voice_action = k9_system_pkg.voice_action:main',
            'context = k9_system_pkg.context:main',
            'ollama = k9_system_pkg.ollama_wrap:main',
            'calendar = k9_system_pkg.k9_calendar:main',
            'voice_piper = k9_system_pkg.voice_piper:main',
            'hotword = k9_system_pkg.hotword:main',
            'weather = k9_system_pkg.weather:main',
            'garden = k9_system_pkg.gardentasks:main',
            'k9_stt = k9_system_pkg.k9_stt_ros2:main',
            'logo_test = k9_system_pkg.k9_logo_test:main',
            'intent = k9_system_pkg.intent:main',
            'conversation = k9_system_pkg.conversation_node:main',
            'eye_camera = k9_system_pkg.eye_camera_node:main',
            'k9_rag = k9_system_pkg.rag:main',
            'k9_memory = k9_system_pkg.memory_node:main',
        ],
    },
)
