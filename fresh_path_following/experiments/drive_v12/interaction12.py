"""Complete the two-by-two response readout intervention without modifying the registered arms."""
from plan12 import *
if __name__=='__main__':
    issue('combination',[q for q in design() if q['cohort'] in ('soft','long','mirror')],['hold_both'])
    (H/'bothtrial12.m').write_text((H/'parttrial12.m').read_text().replace('parttrial12(','bothtrial12(').replace('parts12.Policy','both12.Policy'))
    (H/'bothbatch12.m').write_text((H/'partbatch12.m').read_text().replace('partbatch12(','bothbatch12(').replace('parttrial12(','bothtrial12('))
    (H/'both.sh').write_text((H/'parts.sh').read_text().replace('partbatch12(','bothbatch12('))
    a=(H/'+parts12/Policy.m').read_text().replace('self.component=="hold_slow"','self.component=="hold_both"').replace('self.component=="hold_fast"','self.component=="hold_both"')
    (H/'+both12').mkdir(exist_ok=True)
    (H/'+both12/Policy.m').write_text(a)
