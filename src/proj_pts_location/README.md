The `proj_pts_location` package includes the node that implements the computation of the 3D location of an apple (expressed in the map frame), given its 2D detection (bounding box).

It subscribes to the `/apple_detection/bbox_coords` topic, published by the `detection_node`, to the raw image of the depth camera, and to the information of the color and depth camera, and using a combination of intrinsic and extrinsic transformations it computes the 3D coordinates as the mean of the respective coordinates of the points closest to the center of the 2D detection.

It publishes the location through the `/point_3D` topic.