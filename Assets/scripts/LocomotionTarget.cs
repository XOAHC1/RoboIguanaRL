using UnityEngine;
using Unity.MLAgents;

namespace RoboIguanaRL
{
    public class LocomotionTarget
    {
        /// <summary>
        /// 3-Dimensional target position for the Robot to reach.
        /// </summary>
        public Vector3 TargetPosition;

        /// <summary>
        /// Desired mode of locomotion. 
        ///     integer representation: 
        ///         "Swimming": 0,
        ///         "Walking": 1
        ///     
        /// </summary>
        public string LocomotionMode;

        public LocomotionTarget(Vector3 targetPosition, string locomotionMode)
        {
            TargetPosition = targetPosition;
            LocomotionMode = locomotionMode;
        }
    }
}