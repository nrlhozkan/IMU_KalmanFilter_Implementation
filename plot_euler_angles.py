#!/usr/bin/env python3
import argparse
import pandas as pd
import matplotlib.pyplot as plt


def main():
	parser = argparse.ArgumentParser(description="Plot Euler angles from CSV")
	parser.add_argument(
		"name",
		nargs="?",
		default="euler_angles_kf_accel",
		help="Base name of CSV file (without .csv). Default: euler_angles_kf_accel",
	)
	args = parser.parse_args()

	csv_path = f"{args.name}.csv"
	png_path = f"{args.name}.png"

	data = pd.read_csv(csv_path)

	fig, axes = plt.subplots(3, 1, figsize=(12, 9))

	axes[0].plot(data['iteration'], data['psi'], 'b-', linewidth=2)
	axes[0].grid(True)
	axes[0].set_ylabel('Angle (degrees)', fontsize=10)
	axes[0].set_title('Psi (Yaw) vs Iteration', fontsize=12, fontweight='bold')

	axes[1].plot(data['iteration'], data['theta'], 'r-', linewidth=2)
	axes[1].grid(True)
	axes[1].set_ylabel('Angle (degrees)', fontsize=10)
	axes[1].set_title('Theta (Pitch) vs Iteration', fontsize=12, fontweight='bold')

	axes[2].plot(data['iteration'], data['phi'], 'g-', linewidth=2)
	axes[2].grid(True)
	axes[2].set_xlabel('Iteration', fontsize=10)
	axes[2].set_title('Phi (Roll) vs Iteration', fontsize=12, fontweight='bold')

	plt.tight_layout()
	plt.savefig(png_path, dpi=150, bbox_inches='tight')
	print(f"Plot saved to {png_path}")


if __name__ == "__main__":
	main()