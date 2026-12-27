// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

using Newtonsoft.Json;

namespace UnityProjectAirSim.Config
{
    /// <summary>
    /// A world that the simulator has made itself. All places are in NED coordinates, see
    /// core_sim/world/generated_world.hpp.
    /// </summary>
    public class WorldConfig
    {
        [JsonProperty(PropertyName = "is-indoors")]
        public bool IsIndoors { get; set; }

        [JsonProperty(PropertyName = "models")]
        public WorldModelConfig[] Models { get; set; }

        [JsonProperty(PropertyName = "things")]
        public WorldThingConfig[] Things { get; set; }

        // What moves on its own path
        [JsonProperty(PropertyName = "movers")]
        public WorldMoverConfig[] Movers { get; set; }

        [JsonProperty(PropertyName = "lamps")]
        public WorldLampConfig[] Lamps { get; set; }

        [JsonProperty(PropertyName = "ground")]
        public WorldGroundConfig Ground { get; set; }
    }

    public class WorldModelConfig
    {
        [JsonProperty(PropertyName = "name")]
        public string Name { get; set; }

        // How many meshes each look has. The first look is for close things.
        [JsonProperty(PropertyName = "looks")]
        public int[] Looks { get; set; }

        // How many meshes each part has that moves in relation to the rest
        [JsonProperty(PropertyName = "parts")]
        public int[] Parts { get; set; }
    }

    public class WorldMoverConfig
    {
        [JsonProperty(PropertyName = "name")]
        public string Name { get; set; }

        [JsonProperty(PropertyName = "model")]
        public int Model { get; set; }
    }

    public class WorldThingConfig
    {
        [JsonProperty(PropertyName = "name")]
        public string Name { get; set; }

        [JsonProperty(PropertyName = "model")]
        public int Model { get; set; }

        [JsonProperty(PropertyName = "place")]
        public float[] Place { get; set; }

        [JsonProperty(PropertyName = "turn")]
        public float[] Turn { get; set; }  // x, y, z, w

        [JsonProperty(PropertyName = "size")]
        public float Size { get; set; }
    }

    public class WorldLampConfig
    {
        [JsonProperty(PropertyName = "place")]
        public float[] Place { get; set; }

        [JsonProperty(PropertyName = "color")]
        public float[] Color { get; set; }

        [JsonProperty(PropertyName = "lumens")]
        public float Lumens { get; set; }

        [JsonProperty(PropertyName = "straight-down")]
        public float StraightDown { get; set; }  // cd

        [JsonProperty(PropertyName = "reach")]
        public float Reach { get; set; }

        [JsonProperty(PropertyName = "angle")]
        public float Angle { get; set; }  // degrees
    }

    public class WorldGroundConfig
    {
        [JsonProperty(PropertyName = "place")]
        public float[] Place { get; set; }

        [JsonProperty(PropertyName = "step")]
        public float Step { get; set; }

        [JsonProperty(PropertyName = "count")]
        public int Count { get; set; }

        [JsonProperty(PropertyName = "materials")]
        public string[] Materials { get; set; }
    }
}
