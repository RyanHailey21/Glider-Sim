import matplotlib.pyplot as plt
import numpy as np
from sim.geometry import DecodedDesign

def plot_flight_path(info_dict):
    """Plots the recorded (x, z) trajectory from the evaluation info dictionary."""
    if "history" not in info_dict:
        print("No history data to plot.")
        return
        
    history = info_dict["history"]
    x = history["x"]
    z = history["z"]
    
    plt.figure(figsize=(10, 5))
    plt.plot(x, z, label="Flight Path", color='blue')
    
    # Ground representation
    plt.axhline(0, color='brown', linestyle='--', label="Ground")
    
    plt.title("Glider Trajectory")
    plt.xlabel("Horizontal Distance (m)")
    plt.ylabel("Altitude (m)")
    plt.grid(True)
    plt.legend()
    plt.axis("equal") # keep aspect ratio 1:1 so dive vs glide angles look correct
    
    # Ensure axes limits encapsulate everything
    plt.ylim(bottom=-1)
    
    plt.show(block=False)

def plot_glider_schematic(design: DecodedDesign, mass):
    """Draws a 2D top-down schematic of the glider configuration."""
    fig, ax = plt.subplots(figsize=(8, 8))
    
    # Airframe bodies: Main wing and Tail
    # Wing is a trapezoid: root chord on center, tip chord at b/2
    b_half = design.b / 2.0
    xw_ac = design.xw_ac
    
    # Coordinates for right half wing (Top down: x is flow direction (upwards), y is spanwise)
    # Origin is wing root leading edge (0,0). So AC is at xw_ac.
    # We'll plot X-axis as fuselage length, Y-axis as span. 
    # NOTE: In our physics, 'x' is body forward, 'z' is body down, 'y' is right wing.
    
    # Wing Outline
    # Leading edge root = 0, Tip LE sweeps back by some amount... let's assume no sweep, un-swept LE for visualization
    w_le_y = [0, b_half, b_half, 0, -b_half, -b_half, 0]
    w_x = [0, 0, -design.ct, -design.cr, -design.ct, 0, 0] 
    ax.plot(w_le_y, w_x, 'b-', linewidth=2, label="Wing")
    ax.fill(w_le_y, w_x, alpha=0.2, color='blue')
    
    # Fuselage proxy (just a line from wing LE (0) to tail AC (xt_ac))
    ax.plot([0, 0], [0, design.xt_ac], 'k-', linewidth=3, label="Fuselage")
    
    # Tail Outline (approx rectangular for simplicity at Tail AC)
    t_span = np.sqrt(design.St * 3.0) # assume AR=3 for drawing
    t_chord = design.St / t_span
    t_y = [-t_span/2, t_span/2, t_span/2, -t_span/2, -t_span/2]
    # Center tail rect around xt_ac
    t_x = [design.xt_ac + t_chord/2, design.xt_ac + t_chord/2, design.xt_ac - t_chord/2, design.xt_ac - t_chord/2, design.xt_ac + t_chord/2]
    
    ax.plot(t_y, t_x, 'g-', linewidth=2, label="Tail")
    ax.fill(t_y, t_x, alpha=0.2, color='green')
    
    # Plot COM
    ax.plot(0, mass.x_com, 'rX', markersize=10, label="COM")
    
    # Plot Payloads 
    for i, p in enumerate(design.payloads):
        ax.plot(0, p.x, 'mo', markersize=8, label=f"Payload {i+1}" if i==0 else None)
        
    ax.set_aspect('equal')
    ax.set_title("Glider Top-Down Configuration")
    ax.set_xlabel("Span (y)")
    ax.set_ylabel("Body Length (x)")
    ax.grid(True)
    ax.legend(loc='upper right')
    
    plt.show(block=False)

def plot_design_space(history_span, history_fitness):
    """
    Plots the design space explored by the optimizer.
    For this example, we plot Wing Span vs. Flight Time to show the tradeoffs
    and convergence behavior across all evaluations.
    """
    plt.figure(figsize=(8, 6))
    
    # Filter out penalties (which show up as -1e9 from evaluate_glider)
    valid_span = []
    valid_fitness = []
    valid_evals = []
    
    for i, (s, f) in enumerate(zip(history_span, history_fitness)):
        if f > -100:  # Valid flight times are positive
            valid_span.append(s)
            valid_fitness.append(f)
            valid_evals.append(i)
            
    if not valid_span:
        print("No valid flights found to plot in the design space.")
        plt.close()
        return
    
    # Plot valid evaluated points as a scatter plot
    scatter = plt.scatter(valid_span, valid_fitness, c=valid_evals, cmap='viridis', alpha=0.6, edgecolors='none')
    
    cbar = plt.colorbar(scatter)
    cbar.set_label('Evaluation sequence')
    
    plt.title("Valid Design Space: Wing Span vs Flight Time")
    plt.xlabel("Tested Wing Span (m)")
    plt.ylabel("Flight Time (s)")
    plt.grid(True, alpha=0.3)
    
    # Highlight the best point found
    best_idx = np.argmax(valid_fitness)
    plt.plot(valid_span[best_idx], valid_fitness[best_idx], 'r*', markersize=15, label="Best Design")
    plt.legend()
    
    plt.show(block=False)
