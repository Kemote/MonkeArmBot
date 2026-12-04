#!/usr/bin/env bash
export PXR_PLUGINPATH_NAME="/home/monke/Dev/MonkePipeline/usd_plugins/${PXR_PLUGINPATH_NAME:+:$PXR_PLUGINPATH_NAME}"
USD="/home/monke/Dev/MonkePipeline/samples/MonkeArmBot/MonkeArmBot_Isaac_Scene_usd/MonkeArmBot_Isaac_Scene_usd.usda"
/home/monke/Dev/isaac_sim/isaac-sim.sh --/isaac/startup/create_new_stage=false --exec "open_stage.py $USD"
