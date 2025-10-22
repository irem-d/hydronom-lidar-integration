using System;
using System.Collections.Generic;
using System.Text.Json.Serialization;

public class LidarObstacle
{
    [JsonPropertyName("Position")]
    public Position Position { get; set; }
    [JsonPropertyName("RadiusM")]
    public double RadiusM { get; set; }
}

public class Position
{
    [JsonPropertyName("X")]
    public double X { get; set; }
    [JsonPropertyName("Y")]
    public double Y { get; set; }
}

public class LidarObstaclesMessage
{
    [JsonPropertyName("Obstacles")]
    public List<LidarObstacle> Obstacles { get; set; }
}
