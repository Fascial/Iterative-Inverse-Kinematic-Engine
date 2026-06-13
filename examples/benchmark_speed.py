import os
import sys
import time

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from iik_engine import Robotic_Arm

class BenchmarkRunner:
    def __init__(self):
        self.link_configurations = [3, 10, 50, 100, 500]
        self.target_pos = [1.0, 1.0]
        self.iterations = 1000
        self.lr = 0.5
        
    def run(self):
        print("="*85)
        print(f"{'Iterative Inverse Kinematics Engine - Benchmark BenchmarkRunner':^85}")
        print("="*85)
        print(f"Target Position: {self.target_pos}")
        print(f"Iterations: {self.iterations}")
        print(f"Learning Rate: {self.lr}")
        print("-" * 85)
        
        # Header
        print(f"{'Links':<10} | {'Pure Python Time (s)':<25} | {'C-Extension Time (s)':<25} | {'Speedup':<15}")
        print("-" * 85)
        
        for num_links in self.link_configurations:
            # Create link array
            links = [0.5 for _ in range(num_links)]
            arm = Robotic_Arm(links)
            
            # Python Benchmark
            start_py = time.perf_counter()
            arm.find_angles(self.target_pos, iterations=self.iterations, lr=self.lr)
            end_py = time.perf_counter()
            time_py = end_py - start_py
            
            # C Benchmark
            start_c = time.perf_counter()
            arm.find_angles2(self.target_pos, iterations=self.iterations, lr=self.lr)
            end_c = time.perf_counter()
            time_c = end_c - start_c
            
            # Calculate metrics
            speedup = time_py / time_c if time_c > 0 else 0
            
            print(f"{num_links:<10} | {time_py:<25.5f} | {time_c:<25.5f} | {speedup:.2f}x")
            
        print("="*85)

if __name__ == "__main__":
    runner = BenchmarkRunner()
    runner.run()
