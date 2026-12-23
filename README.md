# BUSTLE: BUs Service Type Line Evaluator

This repository has two versions of a simulator that compares fixed-route, flexible-route and on-demand (door-to-door) transit: BUSTLE, a web version that runs on US bus lines, and the original MATLAB code (FTA_TransitSystems).

## BUSTLE (web version)
![BUSTLE comparing fixed-route, flexible-route and on-demand service on Seattle route 7 and the Blueline in Bozeman, then raising demand in Bozeman](bustle-demo.gif)

**[Open BUSTLE](https://builtnyu.github.io/FTA_TransitSystems/bustle.html)** in your web browser. There is nothing to install.

You can also download `bustle.html` and open it from your computer. An internet connection is needed to look up lines; the B63 example is built in.

- **Pick a bus line** by city or ZIP code. The route alignment comes from the US DOT National Transit Map, so only agencies in that database appear.
- **Set the coverage area** on each side of the line (half a mile to start). Riders are drawn from the 2020 population of the census tracts in that area.
- **Watch and compare** the three services with the same riders on an animated map, with walking, waiting and riding times, riders turned away, fleet size and vehicle miles.
- **Adjust the design:** headways, coverage, demand, waiting and walking time premiums, stop and checkpoint spacing, slack time, fleet size and vehicle capacity.

On-demand vehicles follow Census street centerlines. One-way streets, turn restrictions and traffic are not included. Service designs are scaled from the B63 case study, not taken from agency schedules.

BUSTLE repairs several problems found in the MATLAB code, so its flexible-route and on-demand results differ from the MATLAB code and the published tables. The repairs are listed under "How it works" on the page, and a setting turns most of them off. The MATLAB code in the `matlab` folder is unchanged.

## Citation
Yoon, G., Chow, J. Y. J., & Rath, S. (2022). A simulation sandbox to compare fixed-route, semi-flexible transit, and on-demand microtransit system designs. *KSCE Journal of Civil Engineering*, 26(7), 3043-3062. https://doi.org/10.1007/s12205-022-0995-3

## License
NYU Non-Commercial Research License. See [LICENSE.md](LICENSE.md). Leaflet, included in BUSTLE, has its own license: see [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md).

## MATLAB version (FTA_TransitSystems)
The MATLAB code and sample datasets are in the [`matlab`](matlab) folder. Keep them together in one folder and run `Main.m` from there.

Theses are codes for the simulation of fixed route, flexible route, and door-to-door service. Some parameters are originated from MTA B63 Bus route, connecting Cobble Hill and Bay Ridge, as an example.
## [Description of files]
### == MAIN CODES ==
#### 1. Main.m
  : functioning as a control panel of inputs, and users can adjust simulation parameters and choose a system to simulation.
#### 2. FixedRoute.m / FlexibleRoute.m / DtD.m
  : representing each system type (fixed route system / flexible route system / door-to-door service) and identifying simulation elements, initialize vehicle information, determine passenger-vehicle matches, and produce simulation outputs by organizing other function accordingly.


### == COMMON FUNCTIONS (with appropriate suffixes) ==
#### 3. IdentPax.m (_Fix,_Flex,_DtD)
  : receiving passenger information and prepare arrays for intermediate outputs
#### 4. Insert.m (_Fix,_Flex,_DtD)
  : conducting insertion heuristic to evaluate candidate routes and archive the best one for each vehicle
#### 5. Dwell.m (_Fix,_Flex,_DtD)
  : processing passenger pickup when staying at stops and determine vehicles’ movement when leaving stops
#### 6. VehBrdAlght.m (_Fix,_Flex,_DtD)
  : determining vehicles’ movement when moving and process passenger pickup and drop-off when arriving at stops

### == SPECIFIC FUNCTIONS FOR FLEXIBLE ROUTE SYSTEM ==
#### 7. PaxApproach.m
  : identifying feasible segments for passengers’ approach
#### 8. EvalSeg.m
  : evaluating candidate routes considering intersections with approaching passengers and archive the best one for each vehicle

### == TECHNICAL FUNCTIONS ==
#### 9. GridDist.m
  : receiving passenger information and prepare arrays for intermediate outputs
#### 10. Navigate.m
  : yielding the anticipated location after a given time or calculate a required time to reach the next point
  
### == ETC ==
#### 11. PaxGen.m
  : generating artificial passengers within the service area according to the demand level if data should be generated
  
### == SAMPLE DATASET ==
#### 12. Pool_N_Random.mat (80/200/400)
