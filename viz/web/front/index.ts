import { OdometryPlugin, type OdometryHost } from './OdometryPlugin.ts';

export default { odometry: (host: OdometryHost) => new OdometryPlugin(host) };
