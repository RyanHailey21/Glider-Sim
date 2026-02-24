import cma
import numpy as np
import concurrent.futures
from typing import Tuple
from sim.design import DesignVector
from sim.evaluate import evaluate_glider
from sim.config import SimConfig

def vector_to_design(vec: np.ndarray) -> DesignVector:
    return DesignVector(
        b=vec[0], cr=vec[1], lambda_=vec[2], iw=vec[3],
        St=vec[4], lt=vec[5], it=vec[6],
        Lf=vec[7], t=vec[8],
        u1=vec[9], u2=vec[10], u3=vec[11],
        x1=vec[12], z1=vec[13],
        x2=vec[14], z2=vec[15],
        x3=vec[16], z3=vec[17],
        Nw_raw=vec[18]
    )

def obj_func(vec: np.ndarray) -> float:
    dv = vector_to_design(vec)
    config = SimConfig()
    fitness, _ = evaluate_glider(dv, config)
    return fitness

def run_optimization(popsize=16, maxiter=50, plot=False) -> Tuple[np.ndarray, float]:
    # initial guess (middle of realistic bounds)
    x0 = [
        1.0, 0.1, 0.5, 0.0,  # wing
        0.02, 0.4, -0.05,    # tail
        0.5, 0.01,           # fuse
        1.0, 1.0, 1.0,       # mass softmax
        0.0, 0.0, 0.1, 0.0, 0.2, 0.0, # mass pos
        3.0                  # Nw
    ]
    
    # Lower bounds
    lb = [
        0.2, 0.02, 0.1, -0.1,  
        0.005, 0.1, -0.2,
        0.2, 0.002,
        -10.0, -10.0, -10.0,
        -0.5, -0.05, -0.5, -0.05, -0.5, -0.05,
        1.0
    ]
    
    # Upper bounds
    ub = [
        3.0, 0.4, 1.0, 0.2,
        0.1, 1.0, 0.1,
        1.0, 0.05,
        10.0, 10.0, 10.0,
        0.5, 0.05, 0.5, 0.05, 0.5, 0.05,
        10.49
    ]
    
    sigma0 = 0.2 # start relatively wide
    
    es = cma.CMAEvolutionStrategy(x0, sigma0, {
        'bounds': [lb, ub],
        'popsize': popsize,
        'maxiter': maxiter,
        'seed': 42,
        'verbose': -9 # Keep it quiet
    })
    
    print(f"Starting CMA-ES (popsize={popsize}, max_iter={maxiter})...")
    
    logger = cma.CMADataLogger().register(es)
    
    # Store history for design space plotting
    history_fitness = []
    history_span = []
    
    while not es.stop():
        solutions = es.ask()
        
        # Non-parallel initial evaluation to avoid process spawn pickling issues 
        # that commonly occur with classes inside scripts without setup.py install.
        # Future enhancement is ProcessPoolExecutor.
        fitnesses = [obj_func(sol) for sol in solutions]
        
        # Log to local arrays
        for sol, fit in zip(solutions, fitnesses):
            history_fitness.append(-fit) # convert back to positive flight time
            history_span.append(sol[0])  # Span is at index 0
            
        es.tell(solutions, fitnesses)
        logger.add()
        es.disp()
        
    res = es.result
    
    if plot:
        pass # Turned off per user request
        
    return res.xbest, res.fbest, history_span, history_fitness
