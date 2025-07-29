1. 同一个姿态有唯一的四元数。
一个四元数可以对应多个不同的欧拉角表示
所以同一个姿态有多个不同的欧拉角表示
1. flange坐标系是末端法兰中心相对于笛卡尔坐标系（基座）的位置描述； tcp坐标系，是工具相对于flange坐标系的位置描述；所有坐标系下保存的点位，其实都是在世界坐标系下的位置，只是在不同坐标系中有不同表示而已。
1. tcp坐标系，是工具相对于flange坐标系的位置描述；工件坐标系是工件相对世界坐标系的位置描述；所以工具在工件坐标系中的位置表示/工件原点在工具中的位置表示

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
