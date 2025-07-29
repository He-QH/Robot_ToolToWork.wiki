# 坐标系转换
* 位置变换关系：平移量、旋转量。

## 举例：工具坐标系转到工件坐标系的位置表示

1. Tool工具坐标系，是工具相对于世界坐标系的位置描述；Work工件坐标系是工件相对世界坐标系的位置描述；所以工具坐标系中的点在工件坐标系中的位置表示：工件坐标系先构建工件的齐次变换矩阵Work（base原点到工件原点的位置变换关系），然后构建工具坐标系的齐次变换矩阵（base原点到工具原点的位置变换关系），然后求逆矩阵Work^-1（工件原点到base原点的位置变换关系，平移量、旋转量）
Work^-1 * Tool （工具原点按照 工件原点到base原点的位置变换关系 变换位置，最后剩下的平移量、旋转量就是工具原点相对工件原点的位置，也就是工具原点在工件坐标系中的位置表示。）



## 举例：工具坐标系中的点的位置转到工件坐标系的位置表示

1. 构建工具坐标系中的点的齐次变换矩阵Tpoint，Work^-1 * Tool  * Tpoint（工具原点按照 工件原点到base原点的位置变换关系 变换位置，最后剩下的平移量、旋转量就是工具原点相对工件原点的位置，再加上工具坐标系中的点相对工具原点的平移量、旋转量，就是工具坐标系中的点相对工件原点的位置）


## 扩展：不同基准坐标系，工具坐标系中的点的位置转到工件坐标系的位置表示

1. 工具坐标系（Tool）：是 工具相对于末端法兰（End Flange） 的坐标系
1. 工件坐标系（Work）：是 工件相对于基坐标系（Base） 的坐标系

1. 构建法兰坐标系的齐次变换矩阵Flange

1. Work^-1 * Flange * Tool  * Tpoint



## 其它
1. 同一个姿态有唯一的四元数。
一个四元数可以对应多个不同的欧拉角表示
所以同一个姿态有多个不同的欧拉角表示
1. flange坐标系是末端法兰中心相对于笛卡尔坐标系（基座）的位置描述； tcp坐标系，是工具相对于flange坐标系的位置描述；所有坐标系下保存的点位，其实都是在世界坐标系下的位置，只是在不同坐标系中有不同表示而已。


```
  /// <summary>
        /// 创建齐次矩阵
        /// </summary>
        /// <param name="x"></param>
        /// <param name="y"></param>
        /// <param name="z"></param>
        /// <param name="rxDeg"></param>
        /// <param name="ryDeg"></param>
        /// <param name="rzDeg"></param>
        /// <returns></returns>
        public DenseMatrix CreateTransformationMatrix(double x, double y, double z, double rxDeg, double ryDeg, double rzDeg)
        {
            // 将角度转换为弧度
            double rx = DegreesToRadians(rxDeg);
            double ry = DegreesToRadians(ryDeg);
            double rz = DegreesToRadians(rzDeg);

            // 构建旋转矩阵（ZYX顺序）
            var Rz = DenseMatrix.OfArray(new double[,]
            {
        { Math.Cos(rz), -Math.Sin(rz), 0 },
        { Math.Sin(rz), Math.Cos(rz), 0 },
        { 0, 0, 1 }
            });

            var Ry = DenseMatrix.OfArray(new double[,]
            {
        { Math.Cos(ry), 0, Math.Sin(ry) },
        { 0, 1, 0 },
        { -Math.Sin(ry), 0, Math.Cos(ry) }
            });

            var Rx = DenseMatrix.OfArray(new double[,]
            {
        { 1, 0, 0 },
        { 0, Math.Cos(rx), -Math.Sin(rx) },
        { 0, Math.Sin(rx), Math.Cos(rx) }
            });

            var rotationMatrix = Rz * Ry * Rx;

            // 构建齐次变换矩阵
            var transformationMatrix = DenseMatrix.CreateIdentity(4);
            transformationMatrix.SetSubMatrix(0, 0, rotationMatrix);
            transformationMatrix[0, 3] = x;
            transformationMatrix[1, 3] = y;
            transformationMatrix[2, 3] = z;

            return transformationMatrix;
        }
        /// <summary>
        /// 提取位置
        /// </summary>
        /// <param name="matrix"></param>
        /// <returns></returns>
        private RobotCartesianPos ParseMatrixData(Matrix<double> matrix)
        {
            RobotCartesianPos robotCartesianPos = new RobotCartesianPos();
            // 提取平移分量
            robotCartesianPos.X = matrix[0, 3];
            robotCartesianPos.Y = matrix[1, 3];
            robotCartesianPos.Z = matrix[2, 3];
            //提取旋转
            var rotation = matrix.SubMatrix(0, 3, 0, 3);
            double rx, ry, rz;

            if (Math.Abs(rotation[2, 0]) >= 1.0)
            {
                // 万向锁情况（sin(ry) = ±1）
                rz = 0;
                ry = -Math.Asin(rotation[2, 0]);
                rx = Math.Atan2(-rotation[0, 1], rotation[0, 0]);
            }
            else
            {
                ry = -Math.Asin(rotation[2, 0]);
                double cosRy = Math.Cos(ry);
                rz = Math.Atan2(rotation[1, 0] / cosRy, rotation[0, 0] / cosRy);
                rx = Math.Atan2(rotation[2, 1] / cosRy, rotation[2, 2] / cosRy);
            }
            robotCartesianPos.Rx = Utility.Rad2Deg(rx);
            robotCartesianPos.Ry = Utility.Rad2Deg(ry);
            robotCartesianPos.Rz = Utility.Rad2Deg(rz);
            return robotCartesianPos;
        }


//工具转工件
        private RobotCartesianPos TransToolToWork()
        {
            RobotCartesianPos tempCartesianPos = new RobotCartesianPos();
            if (robot == null)
            {
                tempCartesianPos.X = 0;
                tempCartesianPos.Y = 0;
                tempCartesianPos.Z = 0;
                tempCartesianPos.Rx = 0;
                tempCartesianPos.Ry = 0;
                tempCartesianPos.Rz = 0;
            }
            else
            {
                RobotStates robotStates = robot.states();

                //存在工件坐标系，把tcp_pose转成工件坐标系的表示
                if (this.robotSingleData.dicRobotWork.ContainsKey(strWorkName))
                {
                    RobotOffset dicOffset = this.robotSingleData.dicRobotWork[strWorkName];

                    //构建工件的齐次变换矩阵
                    var martrix_Work = CreateTransformationMatrix(dicOffset.X, dicOffset.Y, dicOffset.Z, dicOffset.Rx, dicOffset.Ry, dicOffset.Rz);


                    // 构建TCP的齐次变换矩阵
                    double rz = 0;
                    double ry = 0;
                    double rx = 0;
                    Utility.Quat2EulerZYX(robotStates.tcp_pose[3], robotStates.tcp_pose[4], robotStates.tcp_pose[5], robotStates.tcp_pose[6],
                           ref rx, ref ry, ref rz);
                    var martrix_Tcp = CreateTransformationMatrix(robotStates.tcp_pose[0] * 1000, robotStates.tcp_pose[1] * 1000, robotStates.tcp_pose[2] * 1000,
                        Utility.Rad2Deg(rx), Utility.Rad2Deg(ry), Utility.Rad2Deg(rz));

                    // 计算变换后的TCP位姿
                    var transformedTcpPose = martrix_Work.Inverse() * martrix_Tcp;

                    //提取结果
                    tempCartesianPos = ParseMatrixData(transformedTcpPose);

                }
                else
                {
                    //不存在工件坐标系，返回tcp_pose
                    double rz = 0;
                    double ry = 0;
                    double rx = 0;
                    //四元数转欧拉角
                    Utility.Quat2EulerZYX(robotStates.tcp_pose[3], robotStates.tcp_pose[4], robotStates.tcp_pose[5], robotStates.tcp_pose[6],
                           ref rx, ref ry, ref rz);
                    tempCartesianPos.X = robotStates.tcp_pose[0] * 1000;
                    tempCartesianPos.Y = robotStates.tcp_pose[1] * 1000;
                    tempCartesianPos.Z = robotStates.tcp_pose[2] * 1000;
                    tempCartesianPos.Rx = Utility.Rad2Deg(rx);//弧度转角度
                    tempCartesianPos.Ry = Utility.Rad2Deg(ry);
                    tempCartesianPos.Rz = Utility.Rad2Deg(rz);
                    tempCartesianPos.fig = 0;
                }
            }
            return tempCartesianPos;
        }
        //工件转TCP
        private RobotCartesianPos TransWorkToTool(RobotCartesianPos rbtCarPos)
        {
            if (rbtCarPos.sLocalNo == "Work0")
            {
                return rbtCarPos;
            }
            //工件坐标系中的点
            var workPointMatrix = CreateTransformationMatrix(rbtCarPos.X, rbtCarPos.Y, rbtCarPos.Z, rbtCarPos.Rx, rbtCarPos.Ry, rbtCarPos.Rz);
            //工件坐标系的位置
            RobotOffset workOffset = new RobotOffset();
            if (glabalrobotSingleData.dicRobotWork.Keys.Contains(rbtCarPos.sLocalNo))
            {
                workOffset = this.glabalrobotSingleData.dicRobotWork[rbtCarPos.sLocalNo];
            }
            if (robotSingleData.dicRobotWork.Keys.Contains(rbtCarPos.sLocalNo))
            {
                workOffset = this.robotSingleData.dicRobotWork[rbtCarPos.sLocalNo];
            }
            var workMatrix = CreateTransformationMatrix(workOffset.X, workOffset.Y, workOffset.Z, workOffset.Rx, workOffset.Ry, workOffset.Rz);
            //工具坐标系的位置
            ToolParams toolParams = robot.GetCurrentToolParams();
            double tempRx = 0, tempRy = 0, tempRz = 0;
            //四元数转欧拉角
            Utility.Quat2EulerZYX(toolParams.tcp_qw, toolParams.tcp_qx, toolParams.tcp_qy, toolParams.tcp_qz,
                   ref tempRx, ref tempRy, ref tempRz);
            var toolMatrix = CreateTransformationMatrix(toolParams.tcp_x * 1000, toolParams.tcp_y * 1000, toolParams.tcp_z * 1000,
                Utility.Rad2Deg(tempRx), Utility.Rad2Deg(tempRy), Utility.Rad2Deg(tempRz));
            //左乘逆矩阵
            var pointInToolMatrix = toolMatrix.Inverse() * workMatrix * workPointMatrix;
            //从pointInToolMatrix解析出位置
            return ParseMatrixData(pointInToolMatrix);
        }
```
