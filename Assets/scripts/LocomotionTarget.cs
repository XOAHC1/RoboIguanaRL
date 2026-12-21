using UnityEngine;

namespace RoboIguanaRL
{
    /// <summary>
    /// Locomotion Target. Consists of a position and a desired locomotion mode.
    /// </summary>
    [System.Serializable]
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