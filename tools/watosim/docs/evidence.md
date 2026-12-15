# Interpreting the forecast

The **Forecast** button in Reality View displays [the tile predictor](../watosim/tile_forecast.py). It aligns recent simulated LiDAR scans to the current vehicle pose and predicts occupied cells 400 ms ahead. It needs a short history after each reset. The display is advisory and never selects the next control command.

## Transfer across recording parts

The [offline comparison](../watosim/evidence_transfer.py) is a separate experiment. It compares future LiDAR returns in a common frame at multiple horizons. For each method, sum true positives, predictions and reference hits over the selected clips before calculating pooled F1. The disjoint subset reduces overlap between examples. Consecutive clips from one recording do not establish generalization to other routes or dates.

The previous Ring Road experiment found a pooled F1 of 0.3120 for the candidate and 0.3263 for the latest-return baseline. Retain that baseline in evaluations. These measurements require additional recordings and model files distributed separately from the drive pack.

## Exploratory moving segment from Part 0

The moving segment was chosen after observing that a nearly stationary interval favored persistence. It illustrates a different driving condition. Exclude that segment from the pooled comparison because the selection was retrospective.
