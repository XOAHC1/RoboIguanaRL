using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;
using System.Linq;
using System.Collections.Generic;
using UnityEngine.SceneManagement;
using MathNet.Numerics.Statistics;
using UnityEngine.AI;
using System;

namespace RoboIguanaRL
{
    /// <summary>
    /// RoboIguana reinforcement learning agent that controls locomotion through a CPG controller.
    /// This is the simplified Version, designed to reach targets on a map. The Agent has limited control over the body.
    /// </summary>
    public class SimpleRoboIguanaAgentRL : Agent
    {
        [Header("Physics settings")]
        public bool SaltWater = false;

        /// <summary>
        /// Contact detector for the foot.
        /// </summary>
        [Header("Contact Sensors")]
        public FootForceSensor footFL, footFR, footRL, footRR;

        /// <summary>
        /// Point to observe robot position.
        /// </summary>
        public ArticulationBody obs;
        
        /// <summary>
        /// Contact detector for the back of the robot, to abort training in unsolvable postions.
        /// </summary> 
        public ContactDetector Back;

        /// <summary>
        /// The main articulation body representing the robot's physical body.
        /// </summary>
        [Header("Articulation Body")]
        public ArticulationBody Body;

        /// <summary>
        /// Helper object to handle reward weight import and reward logging.
        /// </summary>
        private TrainingManager training;

        /// <summary>
        /// Central Pattern Generator controller for managing limb oscillations.
        /// </summary>
        private RoboIguanaCPGController CPG;

        /// <summary>
        /// Estimates the energy consumption of the robot.
        /// </summary>
        private RobotEnergyEstimator EnergyEstimator;

        /// <summary>
        /// Requests decsions from the Agent.
        /// </summary>
        private DecisionRequester decisionRequester;

        /// <summary>
        /// Initial positon of the robot.
        /// </summary>
        private Vector3 higherPos, StartingPosition;

        /// <summary>
        /// Initial orientation of the robot.
        /// </summary>
        private Quaternion StartingOrientation;

        /// <summary>
        /// Contains <c>ArticulationBody</c> elements of all components of the robot.
        /// </summary>
        private List<ArticulationBody> ComponentABs;

        /// <summary>
        /// Number of physics steps to wait at the begin of an episode, to let the robot settle.
        /// </summary>
        private int waiting;
        private readonly int waitSteps = 150;

        /// <summary>
        /// Number of agent decisions until new target inputs are generated.
        /// </summary>
        private int nextTargetSteps, nextTargetFreq = 250;

        /// <summary>
        /// Current Target position.
        /// </summary>
        public LocomotionTarget Target;
        private LocomotionTarget[] Targets;

        private int t_idx = 0;

        /// <summary>
        /// Maximum buoyancy output when limited by locomotionMode.
        /// </summary>
        private float BuoyancyLimit;

        private float fixedHeight;

        private bool firstEpisode;

        private float yVel, lastPos;
        private float[] velHist;

        /// <summary>
        /// Control Parameters.
        /// </summary>
        public float LimbPhaseOffset;

        private GaitAnalyser Analysis;

        /// <summary>
        /// Initializes the agent by setting up the CPG controller and resetting the target.
        /// </summary>
        public override void Initialize()
        {
            Debug.Log("RoboIguanaAgentRL: Initialize");

            // Get components
            decisionRequester = GetComponent<DecisionRequester>();

            training = new TrainingManager();
            Analysis = new GaitAnalyser(training.Config["GaitAnalysis"], training.run_id);

            CPG = GetComponent<RoboIguanaCPGController>();
            CPG.Initialize(Analysis);

            EnergyEstimator = GetComponent<RobotEnergyEstimator>();
            ComponentABs = GetComponentsInChildren<ArticulationBody>().ToList();
            ComponentABs.Add(Body);;

            // save starting parameters
            transform.GetPositionAndRotation(out StartingPosition, out StartingOrientation);
            StartingPosition.y += 0.01f;
            var startHeight = training.Config["Swimming"]? 1.5f: 0.5f;
            higherPos = new Vector3(StartingPosition.x, StartingPosition.y+startHeight, StartingPosition.z);

            // apply settings
            MaxStep = training.Config["LongEpisodes"]? 20000: 10000;
            if (training.Config["2D"]) fixedHeight = training.Config["Swimming"]? higherPos.y: StartingPosition.y;
            firstEpisode = true;
            applyPhysicsSettings();

            GetTargets();

            // miscellanious
            yVel = 0f;
            velHist = new float[] {0, 0, 0};

            LogObservations();
            
            Debug.Log("Agent initialization over");
        }

        private void applyPhysicsSettings()
        {
            foreach (ForcePoint FP in GetComponentsInChildren<ForcePoint>())
            {
                FP.SaltWater = SaltWater;
            }

            foreach (ForcePointRoboIguana FP in GetComponentsInChildren<ForcePointRoboIguana>())
            {
                FP.SaltWater = SaltWater;
            }
        }

        private void GetTargets()
        {
            Targets = new LocomotionTarget[]
            {
                new LocomotionTarget(new Vector3(1f, 1.5f, 0f), "Swimming"),
                new LocomotionTarget(new Vector3(2f, 0.1f, 0f), "Walking"),
                new LocomotionTarget(new Vector3(3f, 0.1f, 0f), "Walking"),
                new LocomotionTarget(new Vector3(4f, 1f, 0f), "Swimming"),
            };

            Target = Targets[t_idx];

        }

        /// <summary>
        /// Resets the Robots Positon, CPG and Sensors.
        /// </summary>
        public void ResetRobot()
        {
            if (firstEpisode) firstEpisode = false;
            else {SceneManager.LoadScene(SceneManager.GetActiveScene().buildIndex);}
            waiting = waitSteps;

            // Reset Robot Position
            CPG.DoReset(training.Config["RandomStart"]);

            if (training.Config["Swimming"] || training.Config["Landing"]) Body.TeleportRoot(higherPos, StartingOrientation);

            foreach (ArticulationBody ab in ComponentABs)
            {
                ab.linearVelocity = Vector3.zero;
                ab.angularVelocity = Vector3.zero;
                // drives
                var xDrive = ab.xDrive;
                xDrive.target = 0f;
                ab.xDrive = xDrive;

            }

            // Reset foot contact sensors
            footFL.Reset();
            footFR.Reset();
            footRL.Reset();
            footRR.Reset();
            Back.Reset();
        }

        public new void EndEpisode()
        {
            Debug.Log("Episode ended");

            base.EndEpisode();
        }

        /// <summary>
        /// Called at the beginning of each episode to reset the agent's state, and target.
        /// </summary>
        public override void OnEpisodeBegin()
        {
            Debug.Log("Starting new Epsode");
            // start waiting
            waiting = waitSteps;
            decisionRequester.DecisionPeriod = 99999;

            // set locomotion mode to start value
            // if (training.Config["Transition"]) {training.Config["Swimming"] = true; training.Config["Landing"] = false;}
            if (training.Config["Transition"]) {training.Config["Landing"] = true;}

            training.NewEpisode();
            if (!firstEpisode) {
                if (training.LogHistory) training.LogEpisode();
                Analysis.LogEpisode();
                }

            NextTarget();

            ResetRobot();

            SetReward(0f);
        }

        /// <summary>
        /// Collects state observations and adds them to a VectorSensor.
        /// </summary>
        /// <remarks>
        /// Observed are:
        ///     Target relation:                            3
        ///         Position Error                  3D
        ///         LocomotionMode                  1D
        ///     World State:                                10
        ///         angular velocty                 3D
        ///         up direction                    3D
        ///         Ground contact booleans         4D
        ///     CPG State:                                  16
        ///         Phases                          2D
        ///         Phase shifts                    2D
        ///         Amplitudes                      2D
        ///         Ampltude shifts                 2D
        ///         Orientation offsets             4D
        ///         Orientation offset shifts       4D
        ///     Others:                                     7
        ///         Spine pitch                     2D
        ///         Buoyancy                        2D
        ///         Tail State                      3D
        /// For a total of 37 input dimensions.
        /// </remarks>
        /// <param name="sensor">The vector sensor to add observations to.</param>
        public override void CollectObservations(VectorSensor sensor)
        {
            UpdateTargetIfNecessary();

            // var relTarget = obs.transform.InverseTransformDirection(TargetLinearVelocity);
            var actVel = obs.linearVelocity; actVel.y = yVel;
            var relObserv = obs.transform.InverseTransformDirection(actVel);

            if (training.Config["Analysis"]){
                Debug.Log($"Linear velocity: {actVel} \n Angular velocity: {obs.transform.InverseTransformDirection(obs.angularVelocity)} \n Robot Position: {obs.transform.position}");
                }

            var TargetError = obs.transform.position - Target.TargetPosition;
            var angVel = transform.InverseTransformDirection(obs.angularVelocity);
            var locomotionMode = Target.LocomotionMode == "swimming"? 0f: 1f;

            // target state
            sensor.AddObservation(TargetError);
            sensor.AddObservation(locomotionMode);

            // positional information
            sensor.AddObservation(angVel);
            sensor.AddObservation(obs.transform.up);

            // Contact Booleans
            sensor.AddObservation(footFR.verticalForce);
            sensor.AddObservation(footFL.verticalForce);
            sensor.AddObservation(footRL.verticalForce);
            sensor.AddObservation(footRR.verticalForce);

            // internal state
            var phases = CPG.GetPhases();
            var phaseShifts = CPG.GetPhaseShifts();
            var amps = CPG.GetAmplitudes();
            var ampShifts = CPG.GetAmplitudeShifts();

            sensor.AddObservation(phases[0]);
            sensor.AddObservation(phases.Last());
            sensor.AddObservation(phaseShifts[0]);
            sensor.AddObservation(phaseShifts.Last());
            sensor.AddObservation(amps[0]);
            sensor.AddObservation(amps.Last());
            sensor.AddObservation(ampShifts[0]);
            sensor.AddObservation(ampShifts.Last());
            sensor.AddObservation(CPG.GetOrientationOffsets());
            sensor.AddObservation(CPG.GetOrientationOffsetShifts());


            sensor.AddObservation(CPG.GetSpinePitchState());

            // Buoyancy
            sensor.AddObservation(CPG.GetBuoyancyState());

            // Tail
            sensor.AddObservation(CPG.GetTailState().Values.ToArray());
        }

        /// <summary>
        /// Relays actions received from the policy to control CPG parameters.
        /// </summary>
        /// <remarks>
        /// Possible actions are: 
        ///   continuous:
        ///     for all limb oscillators:
        ///         change intrinsic frequency  4D
        ///         change amplitude            4D
        ///         change orientation          4D
        ///     for the spine:
        ///         change intrinsic frequency  1D
        ///         change amplitude            1D
        //          spine pitch target          1D
        ///     buoyancy:
        ///         change in buoyancy          1D
        ///   discrete:
        ///     Tail:                          
        ///         yaw amplitude               [0, 1, 2]   Will be translated to [-1, 0, 1] later on.
        ///         frequency                   [0, 1]      Tail off/on
        ///         
        /// For a total of 18 action dimensions.
        /// </remarks>
        /// <param name="buffers">The action buffers containing the policy decisions.</param>
        public override void OnActionReceived(ActionBuffers buffers)
        {
            if (training.Config["Analysis"])
                Debug.Log($"Agent Actons: Continuous=[{string.Join(", ", buffers.ContinuousActions.ToArray())}], Discrete=[{string.Join(", ", buffers.DiscreteActions.ToArray())}]");

            var inCont = buffers.ContinuousActions;
            var inDisc = buffers.DiscreteActions;
            var contOut = new float[16];
            var discOut = new int[2];
            // Leg Control
            for (int i = 0; i < 4; i++) {contOut[i] = inCont[0];}       // Leg phase shifts
            for (int i=5;i<9;i++) {contOut[i] = inCont[1];}             // leg Amplitude shift
            for (int i=10;i<14;i++) {contOut[i] = inCont[i - 8];}       // Leg Orientation Offset

            // Spine Control
            contOut[4] = inCont[6];                                     // Spine shift
            contOut[9] = inCont[7];                                     // Spine Amp
            contOut[14] = training.Config["SpinePitch"]?inCont[8]:0;    // Spine Pitch

            // buoyancy
            if (Target.LocomotionMode == "swimming") contOut[15] = inCont[9];
            else {contOut[15] = Math.Clamp(inCont[9], -1, BuoyancyLimit);} // TODO: implement Reward penalty for buoyancy values here

            // Tail
            for (int i = 0; i < 2; i++) discOut[i] = inDisc[i];

            // relay actions to CPG

            ActionBuffers outBuffer = new ActionBuffers(contOut, discOut);

            CPG.ApplyActions(outBuffer);
        }

        private void LogObservations()
        {
            if (!training.Config["GaitAnalysis"])
                return;
            // Analysis.AnalysisState["mode"]  =   locomotionType;
            // Analysis.AnalysisState["xT"]    =   TargetLinearVelocity.x;
            // Analysis.AnalysisState["yT"]    =   TargetLinearVelocity.y;
            Analysis.AnalysisState["vx"]    =   obs.linearVelocity.x;
            Analysis.AnalysisState["vy"]    =   yVel;
            Analysis.AnalysisState["x"]     =   obs.transform.position.x;
            Analysis.AnalysisState["y"]     =   obs.transform.position.y;
            Analysis.AnalysisState["z"]     =   obs.transform.position.z;
            Analysis.AnalysisState["C_FL"]  =   footFL.verticalForce;
            Analysis.AnalysisState["C_FR"]  =   footFR.verticalForce;
            Analysis.AnalysisState["C_RL"]  =   footRL.verticalForce;
            Analysis.AnalysisState["C_RR"]  =   footRR.verticalForce;

            // Extract the robot's pitch and roll relative to the environment's horizontal plane.
            // These are signed values in degrees and account for the robot's current orientation,
            // rather than just the unsigned angle between a projected vector and world up.
            var forward = obs.transform.forward;
            var right   = obs.transform.right;
            var horizontalForward = new Vector3(forward.x, 0f, forward.z);
            var horizontalRight   = new Vector3(right.x, 0f, right.z);
            // Debug.Log($"forward: {horizontalForward}, right: {horizontalRight}");

            float pitch = Mathf.Atan2(forward.y, horizontalForward.magnitude) * Mathf.Rad2Deg;
            float roll = Mathf.Atan2(right.y, horizontalRight.magnitude) * Mathf.Rad2Deg;

            Analysis.AnalysisState["pitch"] = pitch;
            Analysis.AnalysisState["roll"] = roll;

            CPG.LogState();

            Analysis.DoUpdate();
        }

        /// <summary>
        /// Checks target condition and sets new Target if necessary.
        /// </summary>
        private void UpdateTargetIfNecessary()
        {
            if(obs.transform.position.x >= Target.TargetPosition.x) NextTarget();
        }

        /// <summary>
        /// Sets new target position.
        /// </summary>
        private void NextTarget()
        {
            Target = Targets[t_idx];
            t_idx += 1;

            if (Target.LocomotionMode == "Swimming") BuoyancyLimit = 1;
        }

        /// <summary>
        /// Terminates Episode in unsalvagable situations. Applies reward.
        /// </summary>
        public void FixedUpdate()
        {
            
            if (training.Config["2D"]) {
                var p= transform.position; p.y = fixedHeight; transform.position = p; 
                var v= Body.linearVelocity; v.y = 0; Body.linearVelocity = v;
                }

            // wait after reset
            if (waiting > 0)
            {
                waiting--;
                // Debug.Log("waiting");
                if (waiting < Time.fixedDeltaTime) decisionRequester.DecisionPeriod = 10;
                return;
            }

            // keep y velocity up to date
            GetVelocity();

            // update bouyancy limit
            if (Target.LocomotionMode != "Swimming" && BuoyancyLimit >= -0.09) {BuoyancyLimit -= 0.01f; Debug.Log("Target: " + Target.LocomotionMode + "\n bl: " + BuoyancyLimit);}

            // update Robot
            CPG.Step();
            EnergyEstimator.Step();

            LogObservations();

            // evaluate step
            // TerminateIfNecessary();
            UpdateTargetIfNecessary();
            GiveReward();
        }

        /// <summary>
        /// Checks termination condtions and terminates the episode if appropriate.
        /// </summary>
        private void TerminateIfNecessary()
        {
            if (Back.IsTouchingGround)
            {
                Debug.Log("Back is on the ground!");
                training.LinRewards["crash"] = 1/Time.fixedDeltaTime;
                _ = training.GetReward();
                Terminate();
            }
        }

        /// <summary>
        /// Terminates the agent end ends the episode early.
        /// </summary>
        private void Terminate()
        {
            // Debug.Log($"Terminating Agent. \n Traveled distance: {transform.position - StartingPosition} \n Consumed Energy: {EnergyEstimator.CumulatedEnergy} \n Acheived Reward: {GetCumulativeReward()}");
            EndEpisode();
        }
        
        private void GetVelocity()
        {
            for (int i = 0; i < velHist.Length-1; i++)
            {
                velHist[i] = velHist[i+1];
            }

            velHist[^1] = (obs.transform.position.y - lastPos) / Time.fixedDeltaTime;
            lastPos = obs.transform.position.y;

            yVel = (float) velHist.Mean();

            // Debug.Log($"Pos: {obs.transform.position.y}, lastPos: {lastPos}, velHist: ({velHist[0]}, {velHist[1]}, {velHist[2]}) , vel: {yVel}");
        }


        /// <summary>
        /// Gives reward measures to <c>training</c> and applies reward to the agent.
        /// </summary>
        private void GiveReward()
        {
            // // fore and hind leg touching the ground?
            // bool groundContact = (footFL.contact || footFR.contact ) &&  (footRL.contact || footRR.contact);

            // // precalculate velocites
            // var relTarLinVel = obs.transform.InverseTransformDirection(TargetLinearVelocity);
            // var actVel = obs.linearVelocity; actVel.y = yVel;
            // var relVel = obs.transform.InverseTransformDirection(actVel);
            // var relAngVel = obs.transform.InverseTransformDirection(obs.angularVelocity);

            // // linear velocity x
            // training.ExpRewards["xVel"] = (relVel.x - TargetLinearVelocity.x) / ((TargetLinearVelocity.x != 0)? Mathf.Abs(TargetLinearVelocity.x): 0.01f);
            // // linear velocity y
            // training.ExpRewards["yVel"] = (actVel.y - TargetLinearVelocity.y) / ((TargetLinearVelocity.y != 0)? Mathf.Abs(TargetLinearVelocity.y): 0.01f);
            // // linear velocity z
            // training.QuadPenalties["zVel"] = relVel.z;
            // // angular velocity roll
            // training.QuadPenalties["rollRate"] = relAngVel.x;
            // // angular velocity yaw
            // training.ExpRewards["yawRate"] = (relAngVel.y - TargetAngularVelocity.x ) / ((TargetAngularVelocity.x != 0)? Mathf.Abs(TargetAngularVelocity.x): 0.01f);
            // // angular velocity pitch
            // training.ExpRewards["pitchRate"] = (relAngVel.z - TargetAngularVelocity.y) /((TargetAngularVelocity.y != 0)? Mathf.Abs(TargetAngularVelocity.y): 0.01f);
            // // Work
            // training.QuadPenalties["work"] = EnergyEstimator.CurrentEnergy;
            // // ground contact
            // training.LinRewards["groundContact"] = (!(locomotionType == 0) ? 1: -1) * (groundContact ? 1f : 0f);
            // // Tail Status
            // training.LinRewards["tailStatus"] = ((locomotionType == 1) ? 1: 0) * -CPG.GetTailState()["yaw amplitude"] / 40;
            // // swimm height
            // training.ExpRewards["yPos"] = (Body.transform.position.y - higherPos.y)/(StartingPosition.y-higherPos.y);
            // // orientation of the robot
            // training.ExpRewards["orientation"] = (obs.transform.up - Vector3.up).magnitude / 2;

            // AddReward(training.GetReward());
        }

        /// <summary>
        /// Provides heuristic/manual control for testing purposes by keeping all actions at zero.
        /// </summary>
        /// <param name="actionsOut">The action buffers to write heuristic actions to.</param>
        public override void Heuristic(in ActionBuffers actionsOut)
        {
            if (waiting > 0) {
                return;
            }
            // Debug.Log("Mode: \n Swimming: " + training.Config["Swimming"] + "\n Landing: " + training.Config["Landing"]);

            // Provide manual control for testing purposes
            var continuousActionsOut = actionsOut.ContinuousActions;
            var discreteActionsOut = actionsOut.DiscreteActions;


            // Phase shifts
            continuousActionsOut[0] = 0f;
            // amplitude change
            continuousActionsOut[1] = 0f;
            // drection change
            for (int i = 2; i < 6; i++) {
                continuousActionsOut[i] = 0f;
            }
            // spine phase
            continuousActionsOut[6] = -0f;
            // spine amplitudes
            continuousActionsOut[7] = 1f;                                  // yaw
            
            continuousActionsOut[8] = 0;                                   // spine pitch
            continuousActionsOut[9] = -1f;      // buoyancy
            discreteActionsOut[0] = 1;                                      // tail amp
            discreteActionsOut[1] = 0;                                      // tail freq
        

        }
    }
}