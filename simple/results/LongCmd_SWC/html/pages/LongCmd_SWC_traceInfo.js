function RTW_rtwnameSIDMap() {
	this.rtwnameHashMap = new Array();
	this.sidHashMap = new Array();
	this.rtwnameHashMap["<Root>"] = {sid: "LongCmd_SWC"};
	this.sidHashMap["LongCmd_SWC"] = {rtwname: "<Root>"};
	this.rtwnameHashMap["<Root>/AccelRequest"] = {sid: "LongCmd_SWC:1"};
	this.sidHashMap["LongCmd_SWC:1"] = {rtwname: "<Root>/AccelRequest"};
	this.rtwnameHashMap["<Root>/EgoSpeed"] = {sid: "LongCmd_SWC:2"};
	this.sidHashMap["LongCmd_SWC:2"] = {rtwname: "<Root>/EgoSpeed"};
	this.rtwnameHashMap["<Root>/Decel_minus_a"] = {sid: "LongCmd_SWC:8"};
	this.sidHashMap["LongCmd_SWC:8"] = {rtwname: "<Root>/Decel_minus_a"};
	this.rtwnameHashMap["<Root>/EgoSpeed_NotUsed"] = {sid: "LongCmd_SWC:9"};
	this.sidHashMap["LongCmd_SWC:9"] = {rtwname: "<Root>/EgoSpeed_NotUsed"};
	this.rtwnameHashMap["<Root>/NegativePart"] = {sid: "LongCmd_SWC:7"};
	this.sidHashMap["LongCmd_SWC:7"] = {rtwname: "<Root>/NegativePart"};
	this.rtwnameHashMap["<Root>/PositivePart"] = {sid: "LongCmd_SWC:5"};
	this.sidHashMap["LongCmd_SWC:5"] = {rtwname: "<Root>/PositivePart"};
	this.rtwnameHashMap["<Root>/Torque_m_a_r"] = {sid: "LongCmd_SWC:6"};
	this.sidHashMap["LongCmd_SWC:6"] = {rtwname: "<Root>/Torque_m_a_r"};
	this.rtwnameHashMap["<Root>/EngineTorqueReq"] = {sid: "LongCmd_SWC:3"};
	this.sidHashMap["LongCmd_SWC:3"] = {rtwname: "<Root>/EngineTorqueReq"};
	this.rtwnameHashMap["<Root>/BrakeDecelReq"] = {sid: "LongCmd_SWC:4"};
	this.sidHashMap["LongCmd_SWC:4"] = {rtwname: "<Root>/BrakeDecelReq"};
	this.getSID = function(rtwname) { return this.rtwnameHashMap[rtwname];}
	this.getRtwname = function(sid) { return this.sidHashMap[sid];}
}
RTW_rtwnameSIDMap.instance = new RTW_rtwnameSIDMap();
