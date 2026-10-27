import analysis_functions as af

behaviour = "kb+height_land_walk++transit!"
ep = 1


af.load_data()

af.plot_swimming(behaviour, ep)
af.plot_walking(behaviour, ep)
af.plot_target_errors(behaviour, ep)


# af.get_behaviour_df(behaviour)