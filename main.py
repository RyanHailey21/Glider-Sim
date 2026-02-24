import sys
import os

# Add the project root to the python path to allow absolute imports
sys.path.append(os.path.dirname(os.path.abspath(__file__)))

from sim.optimize import run_optimization, vector_to_design
from sim.config import SimConfig
from sim.evaluate import evaluate_glider
from sim.massprops import compute_mass_props
from sim.visualize import plot_flight_path, plot_glider_schematic
import matplotlib.pyplot as plt

def main():
    print("--- 2D Glider Optimizer ---")
    config = SimConfig()
    print(f"Goal: Maximize flight time from z0={config.z0}m with {config.payload_mass_total*1000}g payload.")
    print("Running CMA-ES...")
    
    # Run optimization (using small populations/iters for testing)
    best_vec, best_fitness = run_optimization(popsize=16, maxiter=20, plot=False)
    
    print("\n--- Optimization Complete ---")
    best_time = -best_fitness
    print(f"Best Flight Time: {best_time:.2f} s")
    
    best_design = vector_to_design(best_vec)
    print("\nBest Design Parameters:")
    print(f"  Wing: split into {max(1, int(round(best_design.Nw_raw)))} sections per half-span")
    print(f"  Span: {best_design.b:.2f} m, Root Chord: {best_design.cr:.2f} m")
    print(f"  Tail Area: {best_design.St:.3f} m^2, Tail Arm: {best_design.lt:.2f} m")
    
    # Evaluate one final time to get stats
    _, info = evaluate_glider(best_design, config, track_history=True)
    print(f"  Status: {info['status']}")
    
    # Generate Visuals
    mass = compute_mass_props(best_design, config)
    plot_glider_schematic(best_design, mass)
    plot_flight_path(info)
    
    print("\nVisualizations generated. Close the windows to exit.")
    plt.show(block=True)
    
if __name__ == "__main__":
    main()
