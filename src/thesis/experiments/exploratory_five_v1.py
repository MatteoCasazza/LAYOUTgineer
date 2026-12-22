"""Exploratory five-iteration protocol, unchanged Case1 operators and initial prompts."""
import copy
from thesis.experiments import pilot_iteration_protocol_v1 as previous
from thesis.experiments.pilot_iteration_protocol_v1 import BATCHES,GA,gate,propose,old,reduced
VERSION='case2_exploratory_N5_v1'
FEEDBACK_VERSION='case2_saved_reach_certificate_feedback_v5'
METHODS=previous.METHODS


class Protocol(previous.Protocol):
    __file__=__file__
    def __init__(self,method,extract=None):
        super().__init__(method,extract)
        self.VERSION=VERSION+'_'+method
    def feedback(self,rows,top_k):
        result=super().feedback(rows,top_k);result['schema']=FEEDBACK_VERSION
        for item,row in zip(result['outcomes'],rows):
            value=self.extract(row) if self.extract else row
            if row.get('category')=='reachability_rejected':
                cert=value.get('reachability_certificate')
                if cert:
                    item['reachability_certificate']=copy.deepcopy(cert)
                    item['rejection_scope']='necessary_model_condition; not a timeout, FK trial failure or collision'
                else:item['absent_fields'].append('reachability_certificate:not_saved')
        return result
