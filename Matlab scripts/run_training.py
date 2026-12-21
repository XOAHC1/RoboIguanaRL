from pathlib import Path
import subprocess

script_dir = Path(__file__).resolve().parent
exe = script_dir / "../SimpleExecutable/SMARCUnityHDRP2.exe"
configuration = script_dir / "../simplified_training_configuration.yaml"

subprocess.run(
	[
		"mlagents-learn",
		str(configuration),
	],
	# check=True,
)
