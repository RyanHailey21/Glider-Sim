# Overview
We are designing a 2D physically accurate fixed wing glider simulation. The goal is to iterate through possible design space and optimize for the longest flight duration given the constraints.

# Constraints and Background
The glider is fully 3d printed. The only constraints that the simulation must adhere to are:
- a fixed payload mass of 200g split up across three points that the design team can alter
- The initial launch will occur from a dropped nosedive at 18.8m above ground
- The simulation must optimize for maximum flight time.

# Guidelines
We need to use accurate physics here, trying to avoid approximations where we can. The goal necessarily doesn't have to be the exact real world behavior, but the goal is to find the best glider configuration comparatively, so that we can prototype quickly and see how it performs in real life.
